"""V6 drive transactions. Only a real fault or an actual footprint intrusion trips the guard."""

from __future__ import annotations
import math
import time
from r1_base.protocol import pack, ops, bundle, forward
from .race_preflight import safe_to_start, fault, readback, stationary
from .settings import centi
from .transform import Transform
from .geometry import Pose, body_target, displacement
from .spline import Curve, certify, vec, FLY
from .workcell_config import update_file, read_doc

NS = 1_000_000_000
MAX_NUDGE_MM = 200.0
BRAKE_FOR_QR = object()


def guard(state):
    reason = fault(state)
    if reason:
        raise RuntimeError(reason)
    if state["ops_age_ms"] > 200:
        raise RuntimeError("OPS 断链超过 200 ms")


def running_safe(field, xyyaw):
    d = field.sample(*xyyaw)
    if d.obstacle.startswith("block"):
        limit = -8.0
    elif d.obstacle in ("rough", "storage"):
        # Printed flat mat strips (150 mm wide, no physical wall; real walls stay at 0.0 mm).
        # Allow temporary OPS-drift overlap so station registration can safely pull back to nominal.
        limit = -35.0
    else:
        limit = 0.0
    if d.distance < limit:
        raise RuntimeError(f"车体已侵入 {d.obstacle} {-d.distance:.2f} mm")
    return d.distance


def zero(link, cancel=None):
    before = link.fresh()
    if not stationary(before):
        raise RuntimeError("非静止状态不能清零")
    stamp = time.monotonic_ns()
    epoch = link.request("OPS_CTRL", ops(1), timeout=0.10, attempts=2)
    if not 1 <= epoch <= 65535 or not forward(epoch, before["ops_epoch_id"]):
        raise RuntimeError("清零确认的代次没有前进")

    def confirmed(s):
        guard(s)
        return (
            s["ops_epoch_id"] == epoch
            and s["ops_age_ms"] <= 60
            and abs(s["ekf_x_cmm"]) < 50
            and abs(s["ekf_y_cmm"]) < 50
            and abs(s["ekf_yaw_mdeg"]) < 100
            and stationary(s)
        )

    link.wait(confirmed, 0.12, after=stamp, cancel=cancel)
    return epoch


def write_param(link, param, raw, *, timeout=0.06):
    return link.request(
        "ARM_CMD",
        pack("ARM_CMD", cmd=7, axis_or_param=param, z_final_cmm=raw),
        timeout=timeout,
        receipt=True,
    )


def sync(link, cfg, *, launch=False, axes=True, grip=True, cancel=None):
    """Both launch and connection require fresh readback, even on idempotent SETs."""
    state = link.fresh()
    diag = link.fresh(diag=True)
    if launch:
        scale = link.request(
            "OPS_CTRL",
            ops(6, scale_x=cfg.scale[0], scale_y=cfg.scale[1], yaw_offset=math.radians(-cfg.mount)),
            timeout=0.06,
            receipt=True,
        )
    for i, k in enumerate(("z", "x"), 1):
        value = centi(cfg.limits[k]["max_limit"])
        if diag[k + "_max_cmm"] != value:
            if not axes or (i == 1 and state["z_stat"] & 16):
                raise RuntimeError("Z 已回零或限位待更新，请在未回零时写入并复核")
            write_param(link, i, value)
    # The F429 requires an idle arm for backlash updates. Reconcile
    # both channels, including a transition back to zero compensation.
    for i, key, value in (
        (5, "r_backlash_cdeg", centi(cfg.r_backlash_deg)),
        (6, "x_backlash_cmm", centi(cfg.x_backlash_mm)),
    ):
        if diag[key] != value:
            if not stationary(state):
                raise RuntimeError("回程间隙同步前请停稳底盘")
            write_param(link, i, value)
    bounds = None
    if grip and all(cfg.servo.get(k + "_raw") is not None for k in ("closed", "center", "open")):
        a, _, b = cfg.grip()
        bounds = (a, b)
        if bounds != (diag["grip_closed_raw"], diag["grip_open_raw"]):
            link.request(
                "SERVO_CMD", pack("SERVO_CMD", cmd=3, servo_id=1, pos_or_closed=a, spd_or_open=b)
            )
    sent = time.monotonic_ns()
    gate = write_param(link, 3, centi(cfg.r_safe_z), timeout=0.030 if launch else 0.06)
    if not (state["r_stat"] & 32):
        write_param(link, 4, 0, timeout=0.030 if launch else 0.06)
    if launch:
        expected = tuple(round(v * 10000) for v in cfg.scale)

        def scaled(s):
            guard(s)
            return (s["scale_x_x10000"], s["scale_y_x10000"]) == expected and s["ops_age_ms"] <= 60

        link.wait(scaled, 0.09, after=scale["received_ns"], cancel=cancel)

    # Require a snapshot generated after the write. A UART-buffered frame
    # transmitted before it may finish just after submission.
    def checked_diag(d):
        if d["uptime_ms"] == diag["uptime_ms"]:
            return False
        if (
            len(link.clock.samples) >= 3
            and link.clock.aligned_ns(d["uptime_ms"]) < sent - 1_000_000
        ):
            return False
        readback(d, cfg)
        if bounds and bounds != (d["grip_closed_raw"], d["grip_open_raw"]):
            raise ValueError("夹爪上下界写入后回读不一致")
        return True

    # A lost ACK can leave the fresh diagnostic *before* the cached reply.
    # A plausible early echo still cannot satisfy the post-ACK read.
    # In that one case start one more idempotent write with a new ticket.
    # Never repeat ZERO_ORIGIN or accept a pre-ACK value as final evidence.
    if launch and gate.get("retried"):
        prior = link.fresh(diag=True)
        if sent < prior["received_ns"] <= gate["received_ns"] and checked_diag(prior):
            if cancel is not None and cancel.is_set():
                raise InterruptedError("启动已取消")
            safe_to_start(link.fresh(), cfg)
            diag = prior
            sent = time.monotonic_ns()
            gate = write_param(link, 3, centi(cfg.r_safe_z), timeout=0.030 if launch else 0.06)
    return link.wait(checked_diag, 0.65, diag=True, after=gate["received_ns"], cancel=cancel)


class Drive:
    def __init__(self, link, cancel):
        self.link, self.cancel = link, cancel
        self.transform = None
        self.epoch = None
        self.token = 0
        self.active = None
        self.field = None
        self.run_id = 0
        self.metrics = {}
        self.observed_ns = 0
        self.prepared = None
        self.launch_leg = None
        self.cfg = None
        self.recorder = None

    def pose(self, state=None):
        state = state or self.link.fresh()
        if self.transform is None or state["ops_epoch_id"] != self.epoch:
            raise RuntimeError("当前 OPS 尚未绑定场地")
        return self.transform.apply(state)

    def check(self, state=None):
        if self.cancel.is_set():
            raise InterruptedError("已停止")
        state = state or self.link.fresh()
        try:
            guard(state)
        except RuntimeError as exc:
            if str(exc) == "舵机故障":
                # Filter single-frame USART6 half-duplex EMI glitches during wheel motion.
                t = state["received_ns"]
                state = self.link.wait(
                    lambda s: s["received_ns"] != t, 0.08, cancel=self.cancel
                )
                guard(state)
            else:
                raise
        if (
            self.active
            and self.cfg
            and (not -50 <= state["x_cmm"] <= 500 or state["z_cmm"] < centi(self.cfg.r_safe_z))
        ):
            raise RuntimeError("行驶时 X 或 Z 超出安全包络")
        if self.transform:
            running_safe(self.field, self.pose(state))
        return state

    def next_token(self):
        self.token = (self.token + 1) & 0xFFFFFFFF or 1
        return self.token

    def start(self, cfg, route, qr, *, origin_ns=None, on_bound=None):
        ns = time.monotonic_ns
        start = origin_ns if origin_ns is not None else ns()
        if self.active or self.prepared:
            raise RuntimeError("轨迹正在执行或已预装")
        if self.cancel.is_set():
            raise InterruptedError("启动已取消")
        before = self.link.fresh()
        safe_to_start(before, cfg)
        self.transform = self.epoch = None
        epoch = zero(self.link, self.cancel)
        cleared = ns()
        sync(self.link, cfg, launch=True, axes=False, grip=False, cancel=self.cancel)
        state = self.link.fresh()
        safe_to_start(state, cfg)
        if (
            state["ops_epoch_id"] != epoch
            or abs(state["ekf_x_cmm"]) >= 50
            or abs(state["ekf_y_cmm"]) >= 50
            or abs(state["ekf_yaw_mdeg"]) >= 100
        ):
            raise RuntimeError("同步期间 OPS 已移动或更换代次")
        synced = ns()
        self.transform = Transform.at_start(route.points[0], cfg.mount)
        self.field = route.field
        self.epoch = epoch
        self.check(state)
        path = cfg.paths.root / "r1_mission/run.json"
        last = read_doc(path)
        n = max(int(last.get("run_id", 0)), qr.code.run_id, self.run_id) + 1
        if not 0 < n < 2**53:
            raise ValueError("局号超出范围")
        update_file(path, {"run_id": n}, expected=last)
        self.run_id = n
        self.token = (n * 1024) & 0xFFFFFFFF
        qr.reset(n, ns())
        if on_bound:
            on_bound(n)
        self.cfg = cfg
        self.launch_leg = route.launch(cfg, state)
        self.begin(self.launch_leg)
        self.metrics = dict(
            zero_ms=(cleared - start) / 1e6,
            sync_ms=(synced - cleared) / 1e6,
            launch_ms=(ns() - start) / 1e6,
            run_id=n,
            epoch=epoch,
            route=route.key,
            flyby=self.launch_leg.stage == FLY,
        )
        return self.metrics

    def _upload(self, leg, token):
        parts = bundle(
            token,
            round(min(90.0, 2 * leg.seconds + 6.0) * 1000),
            self.transform.wire(),
            [p.payload() for p in leg.segments],
            flags=leg.flags,
        )
        self.link.upload(parts, self.cancel)

    def _wait_stationary(self, timeout=0.55, *, empty_grip=False, ready_x=False):
        def ok(row):
            return (
                stationary(row)
                and (not empty_grip or (row["grip_flags"] & 63) == 11)
                and (not ready_x or (row["x_stat"] & 0xBF) == 18)
            )

        state = self.check()
        if ok(state) or state["traj_state"] == 3:
            return state
        try:
            return self.link.wait(
                lambda row: (self.check(row) or True) and ok(row),
                timeout,
                cancel=self.cancel,
            )
        except TimeoutError:
            return self.check()

    def preload(self, leg):
        """Use the inactive MCU buffer while an empty wrist is folding.

        COMMIT ends at T_READY. This path has no START, lease, or NUDGE.
        It may run only after the station has finished all corrections.
        """
        state = self._wait_stationary(0.55, empty_grip=True)
        if self.active or self.prepared or not stationary(state) or state["grip_flags"] & 63 != 11:
            raise RuntimeError("预装路线要求底盘静止且空爪已张开")
        token = self.next_token()
        generation = getattr(self.link, "interrupt", 0)
        try:
            self._upload(leg, token)
            after = time.monotonic_ns()
            post = self._wait_stationary(0.45)
            if not stationary(post) or getattr(self.link, "interrupt", 0) != generation:
                raise RuntimeError("预装期间底盘状态变化")
            self.prepared = (token, leg, self.transform, self.epoch, generation, after)
        except BaseException:
            self.link.send("TRAJ_CTRL", pack("TRAJ_CTRL", action=3, token=token))
            raise

    def _release_preload(self, leg):
        token, plan, binding, epoch, generation, after = self.prepared
        try:
            # Even a successful COMMIT cannot authorize travel. Demand a
            # post-COMMIT status, an unchanged binding and a ready physical X.
            self.travel_ready()
            state = self.link.fresh()
            if state["received_ns"] <= after:
                state = self.link.wait(lambda row: True, 0.18, after=after, cancel=self.cancel)
            self.check(state)
            state = self._wait_stationary(0.55, empty_grip=True, ready_x=True)
            self.travel_ready()
            if (
                plan is not leg
                or binding is not self.transform
                or epoch != self.epoch
                or generation != getattr(self.link, "interrupt", 0)
                or state["received_ns"] <= after
                or state["traj_token"] != token
                or state["traj_state"] != 2
                or state["traj_err"]
                or not stationary(state)
                or state["grip_flags"] & 63 != 11
                or state["x_stat"] & 0xBF != 18
            ):
                raise RuntimeError("预装令牌、空爪或收臂确认已失效")
        except BaseException:
            self.abort()
            raise
        self.prepared = None
        return token

    def begin(self, leg):
        if self.active:
            raise RuntimeError("上条轨迹尚未结束")
        token = None
        if self.prepared:
            try:
                token = self._release_preload(leg)
            except RuntimeError:
                if self.cancel.is_set():
                    raise
                token = None
        if token is None:
            self._wait_stationary(0.55)
            self.travel_ready()
            token = self.next_token()
            self._upload(leg, token)
            # A later report may revoke the envelope before START.
            self.travel_ready()
        self._act(token, pack("TRAJ_CTRL", action=1, token=token), 2 * leg.seconds + 6.0)

    def travel_ready(self):
        state = self.check()
        if self.cfg and (
            not -50 <= state["x_cmm"] <= 500 or state["z_cmm"] < centi(self.cfg.r_safe_z)
        ):
            raise RuntimeError("须先收回 X 并抬高 Z")
        return state

    def _act(self, token, payload, timeout):
        try:
            self.link.request("TRAJ_CTRL", payload, timeout=0.08, cancel=self.cancel)
            now = time.monotonic_ns()
            self.observed_ns = now
            self.active = token, now, timeout
            if self.cancel.is_set():
                raise InterruptedError("轨迹启动已取消")
        except BaseException:
            # The controller can have accepted START despite a lost ACK.
            self.active = None
            self.link.send("TRAJ_CTRL", pack("TRAJ_CTRL", action=3, token=token))
            raise

    def abort(self):
        active = self.active or self.prepared
        self.active = self.prepared = None
        if active:
            self.link.send("TRAJ_CTRL", pack("TRAJ_CTRL", action=3, token=active[0]))

    def finish(self, callback=None):
        token, stamp, timeout = self.active
        last = stamp
        stopped_tick = done_tick = None
        try:
            while True:
                state = self.link.wait(lambda s: True, 0.2, after=last, cancel=self.cancel)
                last = state["received_ns"]
                self.check(state)
                self.observed_ns = last
                if last - stamp > timeout * NS:
                    raise TimeoutError("下位机轨迹超时")
                if state["traj_token"] != token:
                    if last - stamp > 100_000_000:
                        raise RuntimeError("轨迹令牌已改变")
                    continue
                phase = state["traj_state"]
                if phase in (5, 6) or state["traj_err"]:
                    raise RuntimeError(f"轨迹异常 {phase} / {state['traj_err']}")
                if callback and callback(state) is BRAKE_FOR_QR:
                    return self.stop_at_qr(token, last)
                if phase == 4 and done_tick is None:
                    done_tick = state["tick_ms"]
                if phase != 4:
                    done_tick = None
                if phase == 4 and stationary(state) and state["wheel_fault_mask"] == 240:
                    # A zero crossing can precede a delayed last wheel update.
                    # Retain two STOPPED reports *and* drain the terminal
                    # feedback interval (65 ms lag plus one wheel scan).
                    age = (state["tick_ms"] - done_tick) & 0xFFFFFFFF
                    if stopped_tick is None:
                        stopped_tick = state["tick_ms"]
                    elif (
                        100 <= age < 0x80000000
                        and 16 <= ((state["tick_ms"] - stopped_tick) & 0xFFFFFFFF) < 200
                    ):
                        self.active = None
                        return state
                    elif ((state["tick_ms"] - stopped_tick) & 0xFFFFFFFF) >= 200:
                        stopped_tick = state["tick_ms"]
                else:
                    stopped_tick = None
        except BaseException:
            self.abort()
            raise

        finally:
            if self.recorder:
                self.recorder.interval("drive", stamp, self.recorder.clock())

    def stop_at_qr(self, token, last):
        """Close the lease. Verify two fresh stationary ABORTED reports."""
        self.link.request("TRAJ_CTRL", pack("TRAJ_CTRL", action=3, token=token), timeout=0.08)
        self.active = None
        tick = None

        def quiet(s):
            nonlocal tick
            self.check(s)
            if s["traj_token"] != token or s["traj_state"] == 6 or s["traj_err"]:
                raise RuntimeError("二维码前制动应答异常")
            if self.cfg and (not -50 <= s["x_cmm"] <= 500 or s["z_cmm"] < centi(self.cfg.r_safe_z)):
                raise RuntimeError("刹停期间机械臂超限")
            if s["traj_state"] != 5 or not stationary(s) or s["wheel_fault_mask"] != 0xF0:
                tick = None
                return False
            now = s["tick_ms"]
            if tick is None or ((now - tick) & 0xFFFFFFFF) >= 200:
                tick = now
            return ((now - tick) & 0xFFFFFFFF) >= 16 and s["received_ns"] - last >= 100_000_000

        return self.link.wait(quiet, 1.5, after=last, cancel=self.cancel)

    def center_qr(self, qr, *, field=None):
        target = Pose(qr[0] * 0.001, qr[1] * 0.001, qr[2])
        now = self.aligned_pose()
        dx, dy, angle = displacement(now, target)
        tight = (
            field is not None
            and math.hypot(dx, dy) > 1.0
            and field.clearance(now.x * 1000.0, now.y * 1000.0, now.yaw) < 12.0
        )
        if tight or math.hypot(dx, dy) > 55.0 or abs(angle) > 2.0:
            self.nudge(dx, dy, angle)
        dx, dy, angle = displacement(self.aligned_pose(), target)
        if math.hypot(dx, dy) > 55.0 or abs(angle) > 2.0:
            raise RuntimeError("二维码板前补行程未收敛")

    def aligned_pose(self):
        x, y, yaw = self.pose()
        return Pose(x * 0.001, y * 0.001, yaw)

    def nudge(self, forward_mm=0.0, left_mm=0.0, yaw_deg=0.0, *, token=None):
        """Station-only measured correction. Reject unverified map sweeps."""
        if self.active or self.prepared or not stationary(self._wait_stationary(0.55)):
            raise RuntimeError("补行程要求底盘静止")
        if math.hypot(forward_mm, left_mm) > MAX_NUDGE_MM + 0.01 or abs(yaw_deg) > 12.01:
            raise ValueError("工位微动超限")
        if not self.transform:
            raise ValueError("微动前需绑定场地图")
        pose = self.aligned_pose()
        self.travel_ready()
        theta = self.transform.yaw_offset
        c, s = math.cos(theta), math.sin(theta)
        x = round((c * forward_mm - s * left_mm) * 10)
        y = round((s * forward_mm + c * left_mm) * 10)
        angle = round(100 * yaw_deg)
        if not (x or y or angle):
            return pose

        def verify(dx, dy, turn):
            target = body_target(pose, dx, dy, turn)
            a, b = [(p.x * 1000, p.y * 1000) for p in (pose, target)]
            delta = vec(a, b)
            # V6.2 mode 0 uses linear XY and two zero yaw tangents.
            # A pure turn sweeps the same interval of attitudes.
            path = Curve(
                a, b, delta, delta, math.hypot(*delta), pose.yaw, math.radians(turn), flags=0
            )
            try:
                certify(self.field, path, 8.0)
            except ValueError as exc:
                # Allow a recovery nudge that strictly pulls out of a flat printed station strip
                # (rough/storage) back into >= 8 mm clearance without approaching any real wall.
                s0 = self.field.sample(pose.x * 1000.0, pose.y * 1000.0, pose.yaw)
                s1 = self.field.sample(target.x * 1000.0, target.y * 1000.0, target.yaw)
                if (
                    s0.distance < 8.0
                    and s0.obstacle in ("rough", "storage")
                    and s0.distance >= -35.0
                    and s1.distance >= max(8.0, s0.distance + 4.0)
                ):
                    steps = max(16, int(math.hypot(*delta) / 2.0) + 1)
                    ok = True
                    for idx in range(steps + 1):
                        pt = path.at(idx / steps)
                        sample = self.field.sample(*pt)
                        if sample.obstacle in ("rough", "storage"):
                            if sample.distance < s0.distance - 1.5:
                                ok = False
                                break
                        elif sample.distance < 8.0:
                            ok = False
                            break
                    if ok:
                        return
                raise RuntimeError("微动未通过 8 mm 连续扫掠认证") from exc

        verify(forward_mm, left_mm, yaw_deg)
        verify((c * x + s * y) * 0.1, (-s * x + c * y) * 0.1, angle * 0.01)
        token = self.next_token() if token is None else token
        data = pack(
            "TRAJ_CTRL",
            action=4,
            token=token,
            mode=0,
            timeout_ms=4500,
            dx_dmm=x,
            dy_dmm=y,
            dyaw_cdeg=angle,
            vmax_mms=550,
            wmax_cdps=6000,
        )
        self._act(token, data, 4.7)
        self.finish()
        return self.aligned_pose()
