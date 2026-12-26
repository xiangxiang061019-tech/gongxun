"""Idle-only OPS calibration and chassis maintenance through existing ROS services."""
from contextlib import contextmanager
import threading
import time

from r1_interfaces.srv import MotorDebug, OpsCommand
from r1_mission.ops_settings import (
    OpsCalibration, load_ops_calibration, save_ops_calibration, stationary_velocity, stop_problem,
)
from r1_mission.workcell_config import try_bus


class OpsBusy(RuntimeError):
    """Motion, stale evidence or ownership conflict. HTTP 409, never enqueue."""


class OpsControls:
    def __init__(self, node, *, clock=time):
        self.n = node
        self.clock = clock
        self.cfg = None
        self.error = ""
        try:
            self.cfg = load_ops_calibration()
        except (ValueError, TypeError, OverflowError, OSError) as exc:
            self.error = f"读取 OPS 标定失败 {exc}"
        self.boot = self.interrupt = self.motion = 0
        self.origin_changed = False
        self.synced_boot = self.uptime = self.synced_at = self.attempt_at = None
        self.quiet_since = self.odom_at = self.odom_key = None
        self.retry_at = 0.
        self.sending = False
        self.trigger = "startup"
        self.last_message = ""

    def abort(self):
        with self.n._lock:
            self.interrupt += 1
            self.quiet_since = None

    def diagnostic(self, d, now):
        """Called under the bridge lock. Never wait for a ROS service in a callback."""
        try:
            up = int(d["lower_uptime_ms"])
            if d["serial_connected"] != "True" or not 0 <= up <= 0xffffffff:
                up = None
        except (ValueError, TypeError, KeyError, OverflowError):
            up = None
        if up is None:
            self.uptime = self.synced_boot = self.quiet_since = None
            return
        if self.uptime is None or up < self.uptime or now - self.n.diagnostic_received_at > 2.:
            if self.boot:
                self.trigger = "reboot" if self.uptime is not None and up < self.uptime else "reconnect"
                self.origin_changed = True
            self.boot += 1
            self.synced_boot = self.quiet_since = self.odom_key = None
            self.retry_at = 0.
        self.uptime = up
        if stop_problem(d, 0., recovery=True):
            self.quiet_since = None
            self.interrupt += 1

    def odometry(self, msg, now):
        try:
            stamp = msg.header.stamp
            key = (stamp.sec, stamp.nanosec)
            v = msg.twist.twist
            stationary = stationary_velocity((v.linear.x, v.linear.y, v.angular.z))
        except (AttributeError, TypeError, ValueError):
            self.quiet_since = None
            return
        if not stationary:
            self.motion += 1
            self.quiet_since = None
        if self.odom_key is not None and key <= self.odom_key:
            return
        self.odom_key = key
        if self.odom_at is None or not 0. <= now - self.odom_at <= .20:
            self.quiet_since = None
        self.odom_at = now
        if stationary and self.uptime is not None and self.quiet_since is None:
            self.quiet_since = now

    def _idle(self, *, recovery=False, after_stop=False):
        n = self.n
        now = self.clock.monotonic()
        if (n._mission_busy() or n._bench_active() or n._arm_segment_token is not None
                or n._pose_owner is not None or n.arm_auto_home.is_active()
                or n.chassis_arm_servo.is_active() or n.tray_cal.is_active()
                or getattr(n, "_arm_track_requests", None)
                or any(isinstance(axis, dict) and (axis.get("moving") or axis.get("home_active"))
                       for axis in (getattr(n, "lower_status", {}).get("arm") or {}).values())
                or getattr(n.mission_status, "stage", "") == "SYNC_OPS"):
            return "任务、运动段或工位操作占用中"
        if reason := stop_problem(n.diagnostic_values, now - n.diagnostic_received_at, recovery=recovery):
            return reason
        if self.uptime is None:
            return "下位机尚未连接"
        if (not after_stop and not recovery and
                (n.diagnostic_values.get("pose_valid") != "True" or n.diagnostic_values.get("motion_blocker"))):
            return "等待 OPS 定位有效、底盘通信就绪"
        # STOP deliberately pauses OPS. Recheck the physical stop bit, all
        # wheels, ownership and the operation generation before sending START.
        if not after_stop and (self.quiet_since is None or self.odom_at is None
                or not 0. <= now - self.odom_at <= .20 or self.odom_at - self.quiet_since < .100):
            return "等待连续 100 ms 新鲜静止里程计"
        return ""

    def status(self):
        with self.n._lock:
            idle = self._idle()
            synced = (self.synced_boot == self.boot and self.uptime is not None
                      and 0. <= self.clock.monotonic() - self.n.diagnostic_received_at <= .60)
            return dict(self.cfg.snapshot() if self.cfg else {}, synced=synced,
                        status="queued" if synced else "pending", synced_at=self.synced_at,
                        last_attempt_at=self.attempt_at, trigger=self.trigger,
                        lower_uptime_ms=self.uptime, message=self.last_message,
                        pending_reason="" if synced else self.error or idle or "等待同步",
                        idle=not idle, idle_reason=idle, can_reinit=not self._idle(recovery=True))

    def _guard(self, generation, *, observing_reset=False, **kw):
        if (generation[:2] != (self.boot, self.interrupt)
                or (not observing_reset and generation[2] != self.motion)):
            raise OpsBusy("下位机重启、底盘移动或操作中止，请重新确认")
        if reason := self._idle(**kw):
            raise OpsBusy(reason)

    def _invalidate(self):
        with self.n._lock:
            self.n.layout_plan = self.n.planned_path = None
            self.n.plan_revision += 1
        self.n.station_controls.invalidate_origin()

    @contextmanager
    def _owner(self, **kw):
        n = self.n
        if not n._mission_command_lock.acquire(blocking=False):
            raise OpsBusy("任务切换或 OPS 操作执行中")
        try:
            lease = try_bus()
            if lease is None:
                raise OpsBusy("比赛或工位正在使用总线")
            with lease:
                with n._lock:
                    generation = self.boot, self.interrupt, self.motion
                    self._guard(generation, **kw)
                    changed = self.origin_changed
                if changed:
                    # No publication from inside the diagnostic callback.
                    self._invalidate()
                    with n._lock:
                        self._guard(generation, **kw)
                        self.origin_changed = False
                yield generation
        finally:
            n._mission_command_lock.release()

    def _send(self, client, req, generation, *, stop_time=None, **kw):
        if not client.service_is_ready():
            raise RuntimeError("r1_base 服务未就绪")
        with self.n._lock:
            self._guard(generation, **kw)
            sent = self.clock.monotonic()
            if stop_time is not None and not .25 <= sent - stop_time <= .35:
                raise RuntimeError("OPS 清零时序超窗，未发送 START，请检查 OPS 状态")
            future = client.call_async(req)
        if not self.n._wait_event(future, 2.):
            future.cancel()
            raise RuntimeError("r1_base 服务响应超时，请检查下位机")
        reply = future.result()
        if reply is None or not reply.success:
            message = str(getattr(reply, "message", "")) or "r1_base 拒绝命令"
            if "运动段执行中" in message:  # frozen R1Base._send_debug_frame gate
                raise OpsBusy(message)
            raise RuntimeError(message)
        return sent, str(reply.message)

    def _push(self, cfg, generation):
        with self.n._lock:
            self._guard(generation)
            self.synced_boot = None
            self.attempt_at = self.clock.time()
        try:
            _, message = self._send(self.n.motor_client, cfg.request(MotorDebug.Request), generation)
        except OpsBusy:
            raise
        except Exception as exc:
            with self.n._lock:
                self.error = str(exc)
                self.retry_at = self.clock.monotonic() + 2.
            message = None
        with self.n._lock:
            self._guard(generation)
        return message

    def _record(self, generation, message):
        # Lock held. A reboot or stop after submission leaves the value pending.
        if message is None or generation != (self.boot, self.interrupt, self.motion) or self.uptime is None:
            return False
        self.synced_boot = self.boot
        self.synced_at = self.clock.time()
        self.retry_at = 0.
        self.error = ""
        self.last_message = message
        return True

    def tick(self):
        with self.n._lock:
            if (not self.cfg or self.sending or self.synced_boot == self.boot
                    or self.clock.monotonic() < self.retry_at or self._idle()):
                return
            self.sending = True
        try:
            threading.Thread(target=self._automatic, name="ops-scale-sync", daemon=True).start()
        except Exception:
            with self.n._lock:
                self.sending = False
            raise

    def _automatic(self):
        http = self.n.station_controls.http
        try:
            # Share the existing control lock with web commands. STOP/estop
            # bypass that lock and can invalidate the operation immediately.
            if not http.acquire(blocking=False):
                return
            try:
                with self._owner() as generation:
                    if self.synced_boot != self.boot:
                        message = self._push(self.cfg, generation)
                        with self.n._lock:
                            self._record(generation, message)
            finally:
                http.release()
        except OpsBusy:
            pass
        except Exception as exc:
            self.n.get_logger().warn(f"OPS 倍率待同步 {exc}")
        finally:
            with self.n._lock:
                self.sending = False

    def save(self, body, *, legacy=False):
        with self._owner() as generation:
            if legacy:
                scale = body.get("position_scale", body.get("scale"))
                alpha = load_ops_calibration().ops_mount_yaw_deg
            else:
                scale = body.get("ops_pos_scale")
                alpha = body.get("ops_mount_yaw_deg")
            cfg = OpsCalibration(scale, alpha)
            if "expected" in body and load_ops_calibration().as_dict() != body["expected"]:
                raise OpsBusy("另一终端已更新标定，请重读后保存")
            message = None
            def submit():
                nonlocal message
                # The old file remains visible until the base has had its
                # final chance to veto a newly active segment.
                message = self._push(cfg, generation)
            save_ops_calibration(cfg.ops_pos_scale, cfg.ops_mount_yaw_deg, before_replace=submit)
            with self.n._lock:
                changed = cfg != self.cfg
                self.cfg, self.synced_boot = cfg, None
                self.trigger = "save"
                synced = self._record(generation, message)
            if changed:
                self._invalidate()
            if not synced:
                # The durable value is retained. The idle worker will retry.
                return dict(ok=True, saved=True, message="已保存，待同步 F429",
                            ops_calibration=self.status())
            return dict(ok=True, saved=True, message="已保存，倍率指令已入队",
                        ops_calibration=self.status())

    def reinit(self):
        # A motor fault may be the reason for reinitialization. Still require
        # independent standstill, command, connection and estop evidence.
        with self._owner(recovery=True) as generation:
            req = MotorDebug.Request()
            req.action = "reinit"
            _, message = self._send(self.n.motor_client, req, generation, recovery=True)
            return dict(ok=True, message=message)

    def _ops(self, text, generation, **kw):
        req = OpsCommand.Request()
        req.command = text
        return self._send(self.n.ops_client, req, generation, **kw)

    def single(self, command):
        # Legacy console. START can also resume an OPS already in STOP.
        kw = dict(after_stop=command.upper() == "START"
                  and self.n.diagnostic_values.get("pose_valid") == "False")
        with self._owner(**kw) as generation:
            try:
                _, message = self._ops(command, generation, **kw)
            finally:
                if command.upper() in ("STOP", "START"):
                    self._invalidate()
            return dict(ok=True, message=message)

    def zero(self):
        with self._owner() as generation:
            # r1_base counts *received* pose frames monotonically. The OPS
            # sequence inside a frame can restart at zero.
            def frame_count():
                try:
                    return int(self.n.diagnostic_values["ops_pose_frames"])
                except (KeyError, TypeError, ValueError, OverflowError):
                    return -1
            with self.n._lock:
                if frame_count() < 0:
                    raise OpsBusy("OPS 反馈计数无效，未执行清零")
            try:
                stop, _ = self._ops("STOP", generation)
                self.clock.sleep(max(0., .300 - (self.clock.monotonic() - stop)))
                start, _ = self._ops("START", generation, after_stop=True, stop_time=stop)
                with self.n._lock:
                    before = frame_count()
                    self.quiet_since = None
                    if before < 0:
                        raise RuntimeError("START 已提交，无法确认 OPS 反馈计数")
            finally:
                # Keep ROS publication and cache invalidation outside the
                # timing window, even if START is refused or interrupted.
                self._invalidate()
            while self.clock.monotonic() - start < 2.5:
                with self.n._lock:
                    # Observation only. R1Base can differentiate the jump to
                    # (0,0) across START as a brief nonzero velocity. There
                    # are no further commands. Still veto any wheel/stop,
                    # reboot or ownership fault, and require a new quiet span.
                    self._guard(generation, after_stop=True, observing_reset=True)
                    d = self.n.diagnostic_values
                    if (self.n.diagnostic_received_at > start and d.get("pose_valid") == "True"
                            and frame_count() > before and not d.get('motion_blocker')
                            and self.quiet_since is not None and self.quiet_since > start
                            and self.odom_at is not None and self.odom_at-self.quiet_since >= .100
                            and self.clock.monotonic() - self.odom_at <= .20):
                        status = {k: d.get(k) for k in (
                            "pose_valid", "ops_flags", "ops_sequence", "ops_pose_frames",
                            "pose_x_mm", "pose_y_mm", "yaw_mdeg", "lower_uptime_ms")}
                        return dict(ok=True, ops=status, interval_ms=round(1000.*(start-stop), 2),
                                    message="已取得 START 后的新 OPS 状态")
                self.clock.sleep(.02)
            raise RuntimeError("已提交 STOP 和 START，未收到新的有效 OPS 状态，请检查定位")
