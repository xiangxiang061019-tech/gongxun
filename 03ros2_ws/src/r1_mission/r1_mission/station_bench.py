"""Idle-only station bench. No second owner of the motors, sensors or TF tree."""
from collections import deque
import json
import math
import re
import threading
import time
from dataclasses import replace

from std_msgs.msg import String

from .arm_executor import load_workcell_poses
from .camera_ops_extrinsic import active
from .camera_station import calibrate_camera, local_origin, measure_mount, save_camera
from .ops_startup import invalidate_origin, refresh_geometry
from .drive_plan import Pose, distance, wrap
from .ops_calibration import OpsDriftCorrector, RigidTransform2D, pose_mm
from .station_calibration import FIXED, RAW, profile
from .station_nudge import MotionError, STATIC_AGE, feedback_age
from .station_runtime import diag_reason, make_session
from .workcell_config import chassis_quiet, try_bus, read_doc

REQUEST = "/r1/stations/request"
STATUS = "/r1/stations/status"
ACTIONS = ("anchor", "reference", "micro", "align", "extrinsic", "mount_yaw")


def anchor_transform(raw, nominal):
    yaw = wrap(nominal.yaw-raw.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    return RigidTransform2D(nominal.x-c*raw.x+s*raw.y, nominal.y-s*raw.x-c*raw.y, yaw)


class StationBench:
    """A job can move only after the UI reserves it and keeps sending a live lease."""

    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(String, STATUS, 10)
        self.sub = node.create_subscription(String, REQUEST, self.receive, 10,
                                            callback_group=node.callback_group)
        self.seen = deque(maxlen=64)
        self.cancel = threading.Event()
        self.pulse = threading.Event()
        self.current = ""
        self.anchor = None
        self._job_faults = None
        self.enabled = False
        self.seq = 0
        self._status_lock = threading.Lock()
        self._report_at = 0.

    def invalidate(self):
        self.anchor = None

    def _publish(self, key, kind, **fields):
        with self._status_lock:
            self._post(key, kind, **fields)

    def _post(self, key, kind, **fields):
        self.seq += 1
        msg = String()
        msg.data = json.dumps(dict(job=key, kind=kind, seq=self.seq, **fields),
                              ensure_ascii=False, allow_nan=False)
        self.pub.publish(msg)

    def event(self, record):
        self._publish(self.current, "progress", event=record)

    def receive(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            key, action = data["job"], data["action"]
            if not re.fullmatch("[a-f0-9]{32}", key):
                return
            if action == "cancel" and key == self.current:
                self.cancel.set()
                if getattr(self, "_action", None) != "mount_yaw":
                    self.node.drive._publish_stop()
                return
            if not 0 <= time.monotonic_ns()-int(data["sent_ns"]) < 750_000_000:
                return
            n = self.node
            with n._mission_lock:
                if action == "invalidate_ops":
                    if not (n._bench_busy or n._selection_busy or n._mission_start_pending
                            or n.state in (2, 3) or getattr(n.drive.segment_client, "_token", 0)):
                        invalidate_origin(n)
                    return
                if action == "pulse":
                    if key == self.current and not self.cancel.is_set():
                        self.last_pulse = time.monotonic()
                        self.pulse.set()
                        if self.last_pulse-self._report_at > .4:
                            self._report_at = self.last_pulse
                            self._publish(key, "alive")
                    return
                if key in self.seen or key == self.current:
                    return
                self.seen.append(key)
                stage = data.get("stage")
                if (action not in ACTIONS or stage not in RAW + FIXED
                        or (action == "extrinsic" and (stage not in FIXED or stage == "STORAGE_2"))
                        or (action == "mount_yaw" and stage not in ("ROUGH_1", "STORAGE_1"))
                        or data.get("confirmed") is not True):
                    self._publish(key, "error", error="无效工位或缺少现场确认")
                    return
                if (n._bench_busy or n._selection_busy or n._mission_start_pending
                        or n.state in (2, 3) or getattr(n.drive.segment_client, "_token", 0)):
                    self._publish(key, "error", error="任务、规划或导航段正在执行")
                    return
                self._job_faults = n._station_faults
                self.current = key
                self._action = action
                n._bench_busy = True
                self.cancel.clear()
                self.pulse.clear()
                self.last_pulse = time.monotonic()
                n._cancel_event.clear()
            self._publish(key, "accepted", stage=stage)
            threading.Thread(target=self._worker, args=(key, stage, action),
                             name="station-bench", daemon=True).start()
        except (ValueError, TypeError, KeyError, OverflowError):
            return

    def stop_reason(self):
        if self.cancel.is_set() or self.node._cancel_event.is_set():
            return "工位操作已中止"
        # A transient fault invalidates the operation even if the next healthy
        # diagnostic arrived before the worker checked its guard.
        if self._job_faults is not None and self._job_faults != self.node._station_faults:
            return "工位底盘状态中断，请重新登记车位"
        if time.monotonic()-self.last_pulse > 1.1:
            self.cancel.set()
            return "网页心跳中断，工位操作已停止"
        return ""

    def read(self):
        raw = self.node._odometry
        if reason := self.node._execution_pose_blocker():
            raise MotionError(f"工位 OPS 反馈过期或无效 (item=None, {reason})")
        if raw is None:
            return None
        return replace(raw, pose=self.tf.apply(raw.pose))

    def wait_arm(self, *, after=None):
        end = time.monotonic()+1.6
        last = "未取得 /odom"
        while time.monotonic() < end:
            if reason := diag_reason(self.node):
                raise MotionError(reason)
            raw = self.node._odometry
            t = time.monotonic()
            rejected = getattr(self.node, "_odom_rejection", "")
            age = feedback_age(raw, t, rejected)
            if (age <= STATIC_AGE and (after is None or raw.stamp > after)
                    and chassis_quiet(self.node._latest_base_diag, t-self.node._dock_diag_at, raw.velocity)):
                return raw
            last = f"age={age*1000:.1f} ms, limit={STATIC_AGE*1000:.0f} ms"
            if rejected:
                last += f", last_reject={rejected}"
            time.sleep(.015)
        raise MotionError(f"底盘未停稳或缺少新 /odom，无法执行工位操作 ({last})")

    def enable(self):
        self.wait_arm()
        self.enabled = True  # Disable on exit even if the response gets lost.
        ok, why = self.node._set_base_motion(True)
        if not ok:
            raise MotionError(why)
        if reason := self.stop_reason():
            raise MotionError(reason)

    def preview(self, stage, result):
        if stage not in FIXED or not result.aligned:
            raise MotionError("单站预演不允许更新此站")
        # This corrector is deliberately private. Do not publish a TF or
        # modify the competition map when the operator runs a bench job.
        scratch = OpsDriftCorrector()
        scratch.transform = self.tf
        scratch.initialized = True
        with self.node._ops_lock:
            samples = self.node._station_samples
        truth = getattr(result, "true_pose", None)
        res = scratch.update_from_window(stage, truth or self.nominal, samples, aligned=True)
        self.event(dict(type="ops_preview", simulated=True, true_pose=pose_mm(truth), **res.as_dict()))
        if not res.accepted:
            raise MotionError(f"Update_OPS 预演未通过 ({res.reason})")

    def _position(self, action, sample=None):
        n = self.node
        self.camera_origin = None
        if sample is None:
            sample = self.wait_arm()
        epoch = int(n._latest_base_diag["lower_uptime_ms"])
        if action == "mount_yaw":
            # Use only *relative* OPS motion to reject vibration. An old
            # competition transform must not bias the camera observation.
            self.tf = anchor_transform(sample.pose, self.nominal)
        elif action in ("extrinsic", "preview"):
            # Never persist a nominal bench origin as an OPS measurement.
            # Prefer a local registration or competition map when available.
            with n._ops_lock:
                tf = n._ops_corrector.transform if n._ops_corrector.initialized else None
            source = "map_ops"
            if tf is None and self.anchor is not None:
                point, anchor, started, faults = self.anchor
                if point == self.nominal and epoch >= started and n._station_faults == faults:
                    tf, source = anchor, "bench_anchor"
            if tf is None:
                origin = local_origin(getattr(n.drive, "field", None), self.nominal)
                tf, source = anchor_transform(sample.pose, origin), "local_only"
            else:
                p = tf.apply(sample.pose)
                if (distance(p, self.nominal) > .155 or
                        abs(wrap(p.yaw-self.nominal.yaw)) > math.radians(12.)):
                    raise MotionError("已有定位与所选三环站不符，请检查工位、车位与 OPS 初值")
            self.tf = tf
            self.camera_origin = source
            self.event(dict(type="camera_origin", source=source, simulated=True))
        elif action in ("anchor", "reference"):
            # Explicitly confirmed by the operator at the physical mark.
            # This is local to the bench. It never mutates map->odom.
            self.tf = anchor_transform(sample.pose, self.nominal)
            self.pending_anchor = (self.nominal, self.tf, epoch, n._station_faults)
        elif self.anchor is not None:
            point, tf, started, faults = self.anchor
            if (point != self.nominal or epoch < started or n._station_faults != faults):
                raise MotionError("当前工位无有效局部基准，请摆正后登记车位")
            self.tf = tf
        else:
            raise MotionError("请先在所选工位标称点登记车位，可随后推偏测试")
        p = self.read()
        if p is None or distance(p.pose, self.nominal) > .155:
            raise MotionError("当前 OPS 超出所选工位附近，禁止执行")

    def _reference_position(self, previous):
        # A new reference binds the current pose to nominal. Use the previous
        # registration for the advisory only, never for motion or a TF update.
        sample = self.wait_arm()
        n = self.node
        if previous is not None:
            point, tf, epoch, faults = previous
            if (point == self.nominal and faults == n._station_faults and
                    int(n._latest_base_diag["lower_uptime_ms"]) >= epoch):
                return tf.apply(sample.pose), "bench_anchor"
        with n._ops_lock:
            tf = n._ops_corrector.transform if n._ops_corrector.initialized else None
        if tf is not None:
            pose = tf.apply(sample.pose)
            if distance(pose, self.nominal) <= .155:
                return pose, "map_ops"
        return self.tf.apply(sample.pose), "nominal"

    def _run(self, stage, action):
        n = self.node
        cp = next(cp for cp in n.mission.checkpoints if cp.stage == stage)
        self.nominal = Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
        if not self.pulse.wait(.9) or self.stop_reason():
            raise MotionError("未取得网页操作心跳")
        refresh_geometry(n)
        previous = self.anchor
        if action in ("anchor", "reference"):
            self.invalidate()
        self.wait_arm()
        n.drive.prepare()
        n.drive.snapshot()
        # Never establish the bench transform from a sample taken before
        # the (potentially expensive) map refresh.
        sample = self.wait_arm(after=time.monotonic())
        direct_preview = (stage in FIXED and action == "align"
                          and active(read_doc(n._poses_path)) is not None)
        self._position("preview" if direct_preview else action, sample)
        if action == "anchor":
            motion = n.drive.station_motion(self.read,
                lambda i: chassis_quiet(n._latest_base_diag, time.monotonic()-n._dock_diag_at, i.velocity),
                lambda: diag_reason(n))
            motion.feedback_detail = lambda: getattr(n, "_odom_rejection", "")
            motion.wait()
        else:
            name = "turntable_view" if profile(stage) == "turntable" else "place_view"
            if action == "extrinsic":
                before = read_doc(n._poses_path)
            poses = load_workcell_poses(n._poses_path, require_saved=True,
                                        live=n._read_arm_state(), selected=name)
            n.arm_executor.poses = poses
            session = make_session(n, cp, bench=self)
            if action == "extrinsic":
                self._pending_camera = before, calibrate_camera(session)
            elif action == "mount_yaw":
                self._mount_result = measure_mount(session)
            elif action == "align":
                session.align_station()
            elif action == "reference" and stage in RAW:
                session.calibrate(action, reference_position=lambda: self._reference_position(previous))
            else:
                session.calibrate(action)
        if reason := self.stop_reason():
            raise MotionError(reason)
        if action in ("anchor", "reference"):
            self.anchor = self.pending_anchor
            self.event(dict(type="anchor", nominal=self.nominal, simulated=True))

    def _worker(self, key, stage, action):
        n = self.node
        self.enabled = False
        self._pending_camera = None
        error = ""
        try:
            lease = try_bus()
            if lease is None:
                raise MotionError("机械臂或比赛正在使用总线")
            with lease:
                try:
                    self._run(stage, action)
                finally:
                    if action != "mount_yaw":
                        n.drive._publish_stop()
                    try:
                        if n.arm_executor._sent:
                            n.arm_executor.stop_issued_axes()
                    finally:
                        if self.enabled:
                            ok, why = n._set_base_motion(False)
                            if not ok:
                                raise MotionError(f"运动禁用未确认，请立即现场检查。{why}")
                        n.drive.checkpoint_reached()
                if action == "mount_yaw":
                    if reason := self.stop_reason():
                        raise MotionError(reason)
                    self.event(dict(self._mount_result, stage=stage))
                if self._pending_camera is not None:
                    if reason := self.stop_reason():
                        raise MotionError(reason)
                    saved = save_camera(n._poses_path, *self._pending_camera)
                    self.invalidate()
                    self.event(dict(type="camera_saved", **saved))
        except Exception as exc:
            error = str(exc) or type(exc).__name__
            n.get_logger().error("[station bench] " + error)
        finally:
            with n._mission_lock:
                self._job_faults = None
                self.current = ""
                n._bench_busy = False
            self._publish(key, "error" if error else "done", error=error, stage=stage)
