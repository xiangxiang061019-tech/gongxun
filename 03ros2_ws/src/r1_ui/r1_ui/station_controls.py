"""Browser control lease for the single station executor owned by r1_mission."""
import json
import secrets
import threading
import time

from std_msgs.msg import String
from r1_mission.camera_ops_extrinsic import active, status as camera_status

from r1_mission.station_calibration import (
    FIXED, LAYERS, RAW, StationStore, mapping_from, profile, view_pose,
)
from r1_mission.workcell_config import arm_positions


class StationControls:
    def __init__(self, bridge, read_poses):
        self.node = bridge
        self.poses = read_poses
        self.store = StationStore(bridge.ring_calib.station_align_path, bridge.ring_calib.ring_station_path)
        self.lock = threading.RLock()
        self.http = threading.Lock()
        self.pub = bridge.create_publisher(String, "/r1/stations/request", 10)
        self.sub = bridge.create_subscription(String, "/r1/stations/status", self.receive, 10,
                                              callback_group=bridge.group)
        self.last_ops = None
        self.ops_sub = bridge.create_subscription(String, "/r1/ops_calibration_status", self.receive_ops, 10,
                                                  callback_group=bridge.group)
        self.job = ""
        self.completed_job = ""
        self.stage = self.action = self.error = ""
        self.kind = "idle"
        self.events = []
        self.seq = 0
        self.last_response = self.last_poll = -1.
        self.started = 0.

    @property
    def active(self):
        return bool(self.job)

    def receive_ops(self, msg):
        try:
            data = json.loads(msg.data)
            last = data["last_update"]
            if last is not None and (not isinstance(last, dict) or last.get("stage") not in FIXED):
                return
            json.dumps(last, allow_nan=False)
            with self.lock:
                self.last_ops = last
        except (KeyError, ValueError, TypeError, OverflowError):
            return

    def _send(self, action):
        msg = String()
        msg.data = json.dumps(dict(job=self.job, action=action, stage=self.stage, confirmed=True,
                                   sent_ns=time.monotonic_ns()))
        self.pub.publish(msg)

    def invalidate_origin(self):
        """Tell an idle mission node to drop any anchor tied to the previous odometry."""
        with self.lock:
            self.last_ops = None
        msg = String()
        msg.data = json.dumps(dict(job=secrets.token_hex(16), action="invalidate_ops",
                                   sent_ns=time.monotonic_ns()))
        self.pub.publish(msg)

    def receive(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                if not self.active or data["job"] != self.job or int(data["seq"]) <= self.seq:
                    return
                self.seq = int(data["seq"])
                self.last_response = time.monotonic()
                kind = data["kind"]
                if kind == "progress":
                    self.events = self.events[-63:]+[data["event"]]
                if kind in ("done", "error"):
                    self.error = str(data.get("error") or "")
                    self.completed_job = self.job
                    self.job = ""
                    self.kind = kind
                elif self.kind != "stopping":
                    self.kind = "running"
        except (ValueError, KeyError, TypeError, OverflowError):
            return

    def tick(self):
        if not self.active:
            return
        with self.lock:
            now = time.monotonic()
            stop = getattr(self.node, "_pose_stop", None)
            if (now-self.last_poll > .95 or now-self.started > 120.
                    or (stop and stop.is_set()) or self.node._mission_busy()):
                self.cancel()
            if now-self.last_response > 3.5 and self.active:
                self.cancel()
                self.error = "任务节点未确认停止，请检查底盘及机械臂状态"
                # Do not unlock other controls while the mission still
                # holds the shared lease. A process crash releases it.
                from r1_mission.workcell_config import try_bus
                lease = try_bus()
                if lease is not None:
                    with lease:
                        if self.node._servo_chassis_stopped() and not self.node._mission_busy():
                            self.job, self.kind = "", "error"

    def start(self, body):
        stage, action = body.get("stage"), body.get("action")
        if (stage not in RAW + FIXED or action not in ("reference", "micro", "align", "anchor", "extrinsic", "mount_yaw")
                or (action == "extrinsic" and (stage not in FIXED or stage == "STORAGE_2"))
                or (action == "mount_yaw" and stage not in ("ROUGH_1", "STORAGE_1"))
                or body.get("confirmed") is not True):
            raise ValueError("请确认工位、操作类型和现场净空")
        node = self.node
        if not node._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("任务切换中")
        try:
            with node._arm_track_io_lock, self.lock:
                if self.active or node._pose_owner is not None:
                    raise RuntimeError("工位或机械臂操作中")
                # A new explicit job may follow a prior soft stop. Hardware
                # estop and every active owner are still checked independently.
                if getattr(node, "_pose_stop", None) is not None:
                    node._pose_stop.clear()
                if reason := node._pose_start_blocker():
                    raise RuntimeError(str(reason))
                if not self.pub.get_subscription_count():
                    raise RuntimeError("未连接比赛工位执行器，请核对服务覆盖层")
                if action != "anchor":
                    arm_positions(node._static_read_arm_state(), time.monotonic())
                    if node._gate_feedback(time.monotonic()) not in (None, node._rotate_gate()):
                        raise RuntimeError("F429 旋转高度尚未同步")
                    if action == "extrinsic":
                        view_pose(self.poses(), "rings")
                    elif action == "mount_yaw":
                        camera = camera_status(self.poses())
                        if not camera.get("calibrated"):
                            raise ValueError(camera.get("error") or "请先标定相机-OPS 外参")
                    elif action != "reference":
                        layer = profile(stage)
                        poses = self.poses()
                        if action != "align" or stage not in FIXED or not active(poses):
                            self.store.load(layer, view_pose(poses, layer), reference_only=action == "micro")
                self.stage, self.action = stage, action
                self.events = []
                self.seq = 0
                self.kind, self.error = "waiting", ""
                self.completed_job = ""
                self.job = secrets.token_hex(16)
                self.started = self.last_poll = self.last_response = time.monotonic()
                try:
                    self._send(action)
                except Exception:
                    self.job, self.kind = "", "error"
                    raise
                return dict(ok=True, job=self.job)
        finally:
            node._mission_command_lock.release()

    def pulse(self, key):
        with self.lock:
            if self.active and self.job == key and self.kind != "stopping":
                self.last_poll = time.monotonic()
                self._send("pulse")
            result = self.status(summary=True)
            if self.action == "mount_yaw":
                result["owned_measurement"] = bool(key and key == self.completed_job
                                                   and not self.active and self.kind == "done"
                                                   and not self.error)
            return result

    def cancel(self, job=None):
        with self.lock:
            if self.active and (not job or job == self.job):
                self.kind = "stopping"
                self._send("cancel")
            return dict(ok=True, active=self.active)

    def status(self, *, summary=False):
        with self.lock:
            result = dict(ok=True, active=self.active, stage=self.stage, action=self.action,
                          kind=self.kind, error=self.error, events=list(self.events),
                          last_ops=getattr(self, "last_ops", None))
        if not summary:
            values = {}
            try:
                camera = camera_status(self.poses())
            except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
                camera = dict(enabled=False, error=str(exc))
            result["camera_ops"] = camera
            for layer in LAYERS:
                item = dict(ready=False, reference=False, error="")
                try:
                    item["view"] = view_pose(self.poses(), layer)
                    doc = self.store.read(layer)
                    item["reference"] = bool(mapping_from(doc, layer, item["view"], reference_only=True))
                    current = mapping_from(doc, layer, item["view"])
                    item.update(ready=True, pixels=current.ref,
                                snapshot=doc.get("calibrated_view_pose"))
                except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
                    item["error"] = str(exc)
                if layer in ("rings", "stacking") and camera.get("mode") != "legacy":
                    if camera.get("enabled"):
                        error = camera["stack_error"] if layer == "stacking" else ""
                        item.update(ready=not error, direct=True, error=error)
                    elif camera.get("error"):
                        item.update(ready=False, error=camera["error"])
                values[layer] = item
            result["profiles"] = values
        return result
