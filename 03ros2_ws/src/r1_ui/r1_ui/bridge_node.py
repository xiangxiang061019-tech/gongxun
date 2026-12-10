#!/usr/bin/env python3
"""ROS2 control and debug web bridge for the R1 competition robot."""

from __future__ import annotations

import json
import math
import mimetypes
import os
import re
import signal
import socket
import struct
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import yaml

from r1_interfaces.action import RunMission
from r1_interfaces.msg import (
    MaterialDetection,
    MissionStatus,
    PickupDetection,
    RingStationDetection,
    TaskCode,
    TaskProgress,
    TurntableDetection,
)
from r1_interfaces.srv import (
    ArmCommand,
    MotorDebug,
    OpsCommand,
    SelectStartZone,
    SetMotionEnabled,
    SetVisionMode,
)

from r1_mission.drive_plan import Pose

from . import qr_maker
from .arm_auto_home import ArmAutoHomer
from .chassis_arm_servo_grab import (
    ChassisArmServoRunner,
    COLOR_NAMES,
    Z_ROTATE_SAFE_MIN_MM,
    _clamp,
    resolve_color_id,
)
from .ring_calib_session import RingCalibSession, normalize_vision_root
from .tray_cal import TrayCalController


STATIC = Path(__file__).resolve().parent / "static"
ARM_CAL_FILE = Path.home() / ".config" / "r1_ui" / "arm_calibration.json"
WORKCELL_POSES_FILE = Path.home() / ".config" / "r1_arm" / "workcell_poses.json"
SAFE_KEY = re.compile(r"^[A-Za-z0-9_]+$")

DEFAULT_ARM_SMOOTH = {
    "0": {"speed_mm_s": 100.0, "accel_mm_s2": 320.0},
    "1": {"speed_mm_s": 75.0, "accel_mm_s2": 160.0},
    "2": {"speed_mm_s": 75.0, "accel_mm_s2": 100.0, "max_limit": 360.0},
}

DEFAULT_WORKCELL_POSES = {
    "travel": {"z": 142.0, "x": 10.0, "r": 0.0},
    "turntable_view": {"z": 142.0, "x": 25.0, "r": 0.0},
    "height_model": {
        "use_parametric": True,
        "floor_z_mm": 0.0,
        "grip_offset_mm": 22.0,
        "material_height_mm": 76.0,
        "stack_clearance_mm": 2.0,
        "default_table_height_mm": 90.0,
        "min_table_height_mm": 70.0,
        "max_table_height_mm": 115.0,
        "tray_deck_height_mm": 43.0,
        "safe_z_mm": 142.0,
        "auto_height_from_radius": True,
        "camera_height_at_view_z_mm": 390.0,
        "focal_radius_k": 90900.0,
        "tof_enabled": False,
        "tof_offset_mm": 0.0,
        "tof_grip_depth_from_top_mm": 35.0,
    },
    "tray_turntable": {
        "enabled": True,
        "servo_id": 2,
        "slot_positions": {"0": 682, "1": 2048, "2": 3413},
        "speed": 500,
        "settle_s": 0.55,
        "load_pose": {"z": 142.0, "x": 20.0, "r": -85.0},
    },
}
HARDWARE_SIGNAL_MAX_AGE_S = 2.0
ARM_TRACK_REQUEST_TIMEOUT_S = 0.25
ARM_TRACK_STOP_RETRY_S = 0.20
ARM_TRACK_STOP_CONFIRM_S = 0.06
ROUTE_STATE_CODE = {
    "IDLE": 0,
    "SELECTED": 1,
    "RUNNING": 3,
    "WAITING_QR": 3,
    "COMPLETED": 4,
    "CANCELED": 5,
    "ERROR": 6,
}
PHASE_CODE = {
    "IDLE": "idle",
    "SELECTED": "planned",
    "RUNNING": "running",
    "WAITING_QR": "running",
    "COMPLETED": "done",
    "CANCELED": "stopped",
    "ERROR": "error",
}
ARM_STATE_NAMES = {
    0: "INIT",
    1: "HOMING",
    2: "READY",
    3: "MOVING",
    4: "FAULT",
    5: "OFFLINE",
    6: "JOG",
    7: "TRAVEL",
    8: "VEL",
}
ARM_FAULT_NAMES = {
    0: "NONE",
    1: "TIMEOUT",
    2: "MOTOR",
    3: "LIMIT",
    4: "ABORTED",
}
ARM_AXIS_META = {
    0: ("Z", "mm"),
    1: ("X", "mm"),
    2: ("R", "deg"),
}
ARM_REJECT_NAMES = {
    0: "NONE",
    1: "NOT_HOMED",
    2: "BAD_STATE",
    3: "QUEUE_FULL",
    4: "Z_BELOW_ROTATE_SAFE_HEIGHT",
}


GRIPPER_CAL_RESULTS = {
    0: "NONE",
    1: "ENTERED",
    2: "EXITED",
    3: "CAPTURED",
    4: "RESTORED",
    5: "APPLIED",
    6: "CLEARED",
    7: "REJECTED",
    8: "TORQUE",
}
GRIPPER_CAL_ERRORS = {
    0: "NONE",
    1: "MODE",
    2: "POSITION",
    3: "STALE",
    4: "MOVING",
    5: "ORDER",
    6: "SLOT",
    7: "RANGE",
}


def _signed_servo_pos(raw: int) -> int:
    """Decode signed-magnitude 15-bit servo position (bit15 sign -> negative angle)."""
    val = int(raw) & 0xFFFF
    return -(val & 0x7FFF) if (val & 0x8000) else val


def _decode_gripper_status(payload_hex: str, rx_s: float) -> dict | None:
    """Decode MSG_GRIPPER_STATUS (0x87) 40-byte payload."""
    try:
        raw = bytes.fromhex(str(payload_hex).strip())
    except ValueError:
        return None
    if len(raw) < 28:
        return None
    pos, err, flags, age_ms, tx_n, rx_n, baud, raw_n, raw_last, mask = struct.unpack_from("<HBBHHHIHBB", raw, 0)
    speed_u16, load_u16, voltage_0p1, temp_c, current_ma, err_status, moving = struct.unpack_from("<HHBBHBB", raw, 18)
    rel_deg_x10 = 0
    zero_raw = 0
    zero_valid = bool(raw[35]) if len(raw) >= 36 else False
    if len(raw) >= 40:
        rel_deg_x10, zero_raw = struct.unpack_from("<hH", raw, 36)
    load_signed = -(load_u16 & 0x3FF) if (load_u16 & 0x400) else (load_u16 & 0x3FF)
    return {
        "pos": pos,
        "pos_signed": _signed_servo_pos(pos),
        "wrapped_negative": bool(pos & 0x8000),
        "err": err,
        "online": bool(flags & 0x01),
        "valid": bool(flags & 0x02),
        "cal_active": bool(flags & 0x04),
        "cal_valid": bool(flags & 0x08),
        "torque_enabled": bool(flags & 0x10),
        "age_ms": age_ms,
        "tx_count": tx_n,
        "rx_count": rx_n,
        "baud": baud,
        "raw_n": raw_n,
        "raw_last": raw_last,
        "captured_mask": mask,
        "speed": speed_u16,
        "load": load_signed,
        "voltage_v": round(voltage_0p1 / 10.0, 1),
        "temp_c": temp_c,
        "current_ma": current_ma,
        "err_status": err_status,
        "moving": bool(moving),
        "zero_valid": zero_valid,
        "rel_deg": round(rel_deg_x10 / 10.0, 1),
        "zero_raw": zero_raw,
        "rx_s": rx_s,
        "payload_hex": payload_hex,
    }


def _decode_gripper_cal_status(payload_hex: str, rx_s: float) -> dict | None:
    """Decode MSG_GRIPPER_CAL_STATUS (0x89) 16-byte payload."""
    try:
        raw = bytes.fromhex(str(payload_hex).strip())
    except ValueError:
        return None
    if len(raw) < 16:
        return None
    flags, mask, res, err, cur_raw, closed_raw, center_raw, open_raw, age_ms, schema, order = struct.unpack_from(
        "<BBBBHHHHHBB", raw, 0
    )
    return {
        "active": bool(flags & 0x01),
        "valid": bool(flags & 0x02),
        "torque_enabled": bool(flags & 0x04),
        "all_captured": bool(flags & 0x08),
        "captured_mask": mask,
        "last_result": res,
        "last_result_name": GRIPPER_CAL_RESULTS.get(res, f"RESULT_{res}"),
        "last_error": err,
        "last_error_name": GRIPPER_CAL_ERRORS.get(err, f"ERROR_{err}"),
        "current_raw": cur_raw,
        "pos_signed": _signed_servo_pos(cur_raw),
        "wrapped_negative": bool(cur_raw & 0x8000),
        "closed_raw": closed_raw,
        "center_raw": center_raw,
        "open_raw": open_raw,
        "position_age_ms": age_ms,
        "schema": schema,
        "point_order": order,
        "rx_s": rx_s,
        "payload_hex": payload_hex,
    }


def _pack_gripper_cal_points(mask: int, closed_raw: int, center_raw: int, open_raw: int) -> dict:
    """Pack op=24 (RK_ARM_OP_GRIPPER_CAL_SET_POINTS) for base_node/rk_rx."""
    packed = struct.pack("<HH", int(closed_raw) & 0xFFFF, int(center_raw) & 0xFFFF)
    target_cmm = struct.unpack("<i", packed)[0]
    return {
        "op": 24,
        "axis": int(mask) & 0x07,
        "target_cmm": target_cmm,
        "speed": int(open_raw) & 0xFFFF,
    }


def _decode_arm_status(payload_hex: str, rx_s: float) -> dict | None:
    """Decode MSG_ARM_STATUS (0x86) little-endian payload into per-axis dict."""
    try:
        raw = bytes.fromhex(str(payload_hex).strip())
    except ValueError:
        return None
    if len(raw) < 28:
        return None
    (
        state,
        fault,
        flags,
        axis,
        pos_cmm,
        target_cmm,
        pos_tenths,
        clear_seq,
        bus_flags,
        tx_failed,
        queue_full,
        clear_status,
        tx_seq_low,
        speed_0p1,
        accel,
    ) = struct.unpack_from("<BBBBiiiBBHHBBHH", raw, 0)
    mpr_cmm = 0
    max_0p1 = 0
    last_reject = 0
    if len(raw) >= 33:
        mpr_cmm, max_0p1, last_reject = struct.unpack_from("<HHB", raw, 28)
    axis_name, unit = ARM_AXIS_META.get(axis, (f"AXIS{axis}", "mm"))
    return {
        "axis": axis,
        "axis_name": axis_name,
        "unit": unit,
        "state": state,
        "state_name": ARM_STATE_NAMES.get(state, f"STATE_{state}"),
        "fault": fault,
        "fault_name": ARM_FAULT_NAMES.get(fault, f"FAULT_{fault}"),
        "flags": flags,
        "homed": bool(flags & 0x01),
        "moving": bool(flags & 0x02),
        "arrived": bool(flags & 0x04),
        "home_active": bool(flags & 0x08),
        "motor_ok": bool(flags & 0x10),
        "pos": round(pos_cmm / 100.0, 2),
        "target": round(target_cmm / 100.0, 2),
        "pos_tenths": pos_tenths,
        "speed": round(speed_0p1 / 10.0, 1),
        "accel": accel,
        "units_per_rev": round(mpr_cmm / 100.0, 2) if mpr_cmm else None,
        "max_limit": round(max_0p1 / 10.0, 1) if max_0p1 else None,
        "last_reject": last_reject,
        "last_reject_name": ARM_REJECT_NAMES.get(last_reject, f"REJECT_{last_reject}"),
        "bus_faulted": bool(bus_flags & 0x01),
        "motion_blocked": bool(bus_flags & 0x02),
        "clear_seq": clear_seq,
        "clear_status": clear_status,
        "tx_failed": tx_failed,
        "queue_full": queue_full,
        "tx_seq_low": tx_seq_low,
        "rx_s": rx_s,
        "payload_hex": payload_hex,
    }


def _http_bytes(url: str, timeout: float = 3.0):
    request = urllib.request.Request(
        url, headers={"Accept": "application/json, image/jpeg, */*"}
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.read(), response.headers, response.status
    except HTTPError as exc:
        body = exc.read()
        raise RuntimeError(
            body.decode("utf-8", "replace")[:400] or str(exc)
        ) from exc
    except URLError as exc:
        raise RuntimeError(f"cannot reach {url}: {exc.reason}") from exc


def _http_json(url: str, timeout: float = 3.0):
    raw, _headers, _status = _http_bytes(url, timeout=timeout)
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except ValueError as exc:
        raise RuntimeError(f"upstream response is not JSON: {url}") from exc


def _quaternion_yaw(message) -> float:
    q = getattr(message, "orientation", None)
    if q is None:
        q = message.rotation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class BridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("r1_ui_bridge")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("board_api", "http://127.0.0.1:8091/api/v3")
        self.declare_parameter("stream_url", "http://127.0.0.1:8090")
        self.declare_parameter("mission_file", "")
        self.declare_parameter("odom_timeout_s", 1.0)
        self.declare_parameter("poll_interval_s", 1.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("mission_startup_scan_enabled", True)
        self.declare_parameter("mission_wait_for_task_code", True)
        self.declare_parameter("replay_start_service", "")
        self.declare_parameter(
            "select_zone_service", "/r1/select_start_zone"
        )
        self.declare_parameter("mission_action", "/r1/run_mission")
        self.declare_parameter(
            "motion_service", "/r1/base/set_motion_enabled"
        )
        self.declare_parameter("arm_service", "/r1/base/arm_command")
        self.declare_parameter("ops_service", "/r1/base/ops_command")
        self.declare_parameter("motor_service", "/r1/base/motor_debug")
        self.declare_parameter(
            "service_reset", "/r1/base/service_reset"
        )
        self.declare_parameter(
            "emergency_stop_service", "/r1/base/emergency_stop"
        )

        p = self.get_parameter
        self.host = str(p("host").value)
        self.port = int(p("port").value)
        self.board_api = str(p("board_api").value).rstrip("/")
        self.stream_url = str(p("stream_url").value).rstrip("/")
        self.odom_timeout_s = float(p("odom_timeout_s").value)
        self.poll_interval_s = float(p("poll_interval_s").value)
        self.map_frame = str(p("map_frame").value)
        self.base_frame = str(p("base_frame").value)
        self.mission_startup_scan_enabled = bool(
            p("mission_startup_scan_enabled").value
        )
        self.mission_wait_for_task_code = bool(
            p("mission_wait_for_task_code").value
        )
        replay_start_service = str(
            p("replay_start_service").value
        ).strip()
        mission_file = str(p("mission_file").value)
        if not mission_file:
            mission_file = str(
                Path(get_package_share_directory("r1_mission"))
                / "config"
                / "mission.yaml"
            )
        self.mission_document = self._load_mission(mission_file)
        self.field_document = json.loads(
            (
                Path(get_package_share_directory("r1_navigation"))
                / "maps" / "competition_field.json"
            ).read_text(encoding="utf-8")
        )

        self.group = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._lock = threading.RLock()
        self._mission_command_lock = threading.Lock()
        self._stop = threading.Event()
        self._httpd = None
        self._http_thread = None
        self._poll_thread = None

        self.mission_status: MissionStatus | None = None
        self.task_message: TaskCode | None = None
        self.odom: Odometry | None = None
        self.odom_received_at = 0.0
        self.planned_path: RosPath | None = None
        self.plan_revision = 0
        self.selected_zone = 0
        self.route_id = 0
        self.motion_enabled = False
        self.mission_goal_handle = None
        self._mission_result_future = None
        self.board_state = {}
        self.board_manifest = {}
        self.board_actions = {}
        self.diagnostic_values = {}
        self.diagnostic_received_at = float("-inf")
        self.base_pose_valid = False
        self.base_pose_received_at = float("-inf")
        self.lower_status = {"arm": {}, "gripper": {}, "gripper_cal": {}, "diag": {}}
        self.events: list[tuple[float, str]] = []
        self.vision_mode = "material"
        self.materials: list[dict] = []
        self.materials_received_at: float | None = None
        self.materials_captured_at: float | None = None
        self._material_stamp_ns = 0
        self.turntable_state: dict | None = None
        self.turntable_received_at: float | None = None
        self.pickup_state: dict | None = None
        self.pickup_received_at: float | None = None
        self.rings_state: dict | None = None
        self.rings_received_at: float | None = None
        self.task_progress = {
            "grab_ok": 0,
            "place_ok": 0,
            "grab_total": 0,
            "place_total": 0,
            "source": "ui",
        }
        self.stream_proc = None
        self._stream_lock = threading.Lock()
        self.arm_auto_home = ArmAutoHomer()
        self.ring_calib = RingCalibSession(
            normalize_vision_root(self.board_api),
            pose_provider=self._current_odom_pose,
        )
        self._saved_gripper_cal: dict[str, int | None] = {
            "closed_raw": None, "center_raw": None, "open_raw": None, "speed": 400,
        }
        self._saved_arm_cal: dict[str, dict[str, float]] = {
            k: dict(v) for k, v in DEFAULT_ARM_SMOOTH.items()
        }
        self._legacy_target_uv: tuple[float, float] | None = None
        self._legacy_kinematics: dict[str, float] = {}
        self._last_gripper_restore_at = float("-inf")
        self._last_arm_cal_restore_at = float("-inf")
        self._gripper_id_ensured = False
        self._arm_track_io_lock = threading.Lock()
        self._arm_track_requests = {}
        self._load_arm_calibration()
        self._init_chassis_arm_servo()
        self.tray_cal = TrayCalController(
            send_arm_cmd=self._send_arm_command,
            read_servo_status=self._read_servo_status,
            load_tray_config=lambda: dict(self._read_workcell_doc().get("tray_turntable") or {}),
            save_tray_config=lambda tt: self.save_workcell_poses({"tray_turntable": tt}),
            gripper_id=1,
            log_fn=self._log,
        )

        qos_path = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(
            MissionStatus,
            "/r1/mission_status",
            self._on_mission_status,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            TaskCode,
            "/r1/task_code",
            self._on_task_code,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            Odometry,
            "/odom",
            self._on_odom,
            20,
            callback_group=self.group,
        )
        self.create_subscription(
            RosPath,
            "/r1/planned_route",
            self._on_planned_path,
            qos_path,
            callback_group=self.group,
        )
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._on_diagnostics,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            Bool,
            "/r1/base/pose_valid",
            self._on_base_pose_valid,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            MaterialDetection,
            "/r1/vision/materials",
            self._on_materials,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            TurntableDetection,
            "/r1/vision/turntable",
            self._on_turntable,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            PickupDetection,
            "/r1/vision/pickup",
            self._on_pickup,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            RingStationDetection,
            "/r1/vision/rings",
            self._on_rings,
            10,
            callback_group=self.group,
        )
        for topic, key in (
            ("/r1/lower/arm_status", "arm"),
            ("/r1/lower/gripper_status", "gripper"),
            ("/r1/lower/gripper_cal_status", "gripper_cal"),
            ("/r1/lower/diag_status", "diag"),
        ):
            self.create_subscription(
                String,
                topic,
                lambda msg, status_key=key: self._on_lower_status(
                    status_key, msg
                ),
                10,
                callback_group=self.group,
            )

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.task_progress_pub = self.create_publisher(
            TaskProgress, "/r1/task_progress", 10
        )
        self.select_zone_client = self.create_client(
            SelectStartZone,
            str(p("select_zone_service").value),
            callback_group=self.group,
        )
        self.mission_client = ActionClient(
            self,
            RunMission,
            str(p("mission_action").value),
            callback_group=self.group,
        )
        self.motion_client = self.create_client(
            SetMotionEnabled,
            str(p("motion_service").value),
            callback_group=self.group,
        )
        self.arm_client = self.create_client(
            ArmCommand,
            str(p("arm_service").value),
            callback_group=self.group,
        )
        self.vision_mode_client = self.create_client(
            SetVisionMode,
            "/r1/vision/set_mode",
            callback_group=self.group,
        )
        self.ops_client = self.create_client(
            OpsCommand,
            str(p("ops_service").value),
            callback_group=self.group,
        )
        self.motor_client = self.create_client(
            MotorDebug,
            str(p("motor_service").value),
            callback_group=self.group,
        )
        self.reset_client = self.create_client(
            Trigger,
            str(p("service_reset").value),
            callback_group=self.group,
        )
        self.estop_client = self.create_client(
            Trigger,
            str(p("emergency_stop_service").value),
            callback_group=self.group,
        )
        self.replay_start_client = (
            self.create_client(
                Trigger,
                replay_start_service,
                callback_group=self.group,
            )
            if replay_start_service
            else None
        )
        self.create_timer(0.03, self._on_arm_track_tick, callback_group=self.group)
        self._log("ROS2 UI bridge started")

    def _load_mission(self, path: str):
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream) or {}
        return document.get("mission", document)

    def _log(self, text: str) -> None:
        with self._lock:
            self.events.append((time.time(), str(text)))
            self.events = self.events[-120:]
        self.get_logger().info(str(text))

    def _on_mission_status(self, message: MissionStatus) -> None:
        previous = None
        with self._lock:
            if self.mission_status is not None:
                previous = self.mission_status.state
            self.mission_status = message
            if message.state == "IDLE" and (
                self.planned_path is not None or self.selected_zone
            ):
                self.planned_path = None
                self.selected_zone = 0
                self.plan_revision += 1
            if message.start_zone:
                self.selected_zone = int(message.start_zone)
        if previous != message.state:
            self._log(f"mission state: {previous or 'none'} -> {message.state}")

    def _on_task_code(self, message: TaskCode) -> None:
        with self._lock:
            self.task_message = message

    def _on_odom(self, message: Odometry) -> None:
        with self._lock:
            self.odom = message
            self.odom_received_at = time.monotonic()

    def _current_odom_pose(self) -> Pose | None:
        with self._lock:
            if (
                self.odom is None
                or (time.monotonic() - self.odom_received_at) > self.odom_timeout_s
            ):
                return None
            p = self.odom.pose.pose.position
            yaw = _quaternion_yaw(self.odom.pose.pose)
            return Pose(float(p.x), float(p.y), float(yaw))

    def _on_planned_path(self, message: RosPath) -> None:
        with self._lock:
            self.planned_path = message
            self.plan_revision += 1
        self._log(f"route received: {len(message.poses)} poses")

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name != "r1_base":
                continue
            values = {
                item.key: item.value for item in status.values
            }
            with self._lock:
                self.diagnostic_values = values
                self.diagnostic_received_at = time.monotonic()
            break

    def _on_base_pose_valid(self, message: Bool) -> None:
        with self._lock:
            self.base_pose_valid = bool(message.data)
            self.base_pose_received_at = time.monotonic()

    def _on_lower_status(self, key: str, message: String) -> None:
        rx_s = round(time.time(), 3)
        rx_mono = time.monotonic()
        if key == "arm":
            decoded = _decode_arm_status(message.data, rx_s)
        elif key == "gripper":
            decoded = _decode_gripper_status(message.data, rx_s)
        elif key == "gripper_cal":
            decoded = _decode_gripper_cal_status(message.data, rx_s)
        else:
            decoded = None
        with self._lock:
            if key == "arm" and decoded is not None:
                arm_map = self.lower_status.get("arm")
                if not isinstance(arm_map, dict):
                    arm_map = {}
                    self.lower_status["arm"] = arm_map
                decoded["rx_mono"] = rx_mono
                arm_map[str(decoded["axis"])] = decoded
            elif key in ("gripper", "gripper_cal") and decoded is not None:
                decoded["rx_mono"] = rx_mono
                self.lower_status[key] = decoded
            else:
                self.lower_status[key] = {
                    "payload_hex": message.data,
                    "rx_s": rx_s,
                }

    def _on_materials(self, message: MaterialDetection) -> None:
        received_at = time.monotonic()
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        items = [
            {
                "color_id": int(m.color_id),
                "color_name": str(m.color_name),
                "center_x": float(m.center_x),
                "center_y": float(m.center_y),
                "area_px": float(m.area_px),
                "radius": float(m.radius),
                "stable": bool(m.stable),
            }
            for m in message.materials
        ]
        with self._lock:
            if received_at <= (self.materials_received_at or 0.0):
                return
            if 0 < stamp_ns <= self._material_stamp_ns:
                return
            self.materials = items
            self.materials_received_at = received_at
            if stamp_ns > self._material_stamp_ns and age_s >= 0:
                self._material_stamp_ns = stamp_ns
                self.materials_captured_at = received_at - age_s
            else:
                self.materials_captured_at = None

    def _on_turntable(self, message: TurntableDetection) -> None:
        now = time.monotonic()
        stamp_ns = int(message.header.stamp.sec) * 1000000000 + int(message.header.stamp.nanosec)
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns <= 0 or not 0 <= age_s <= 0.25:
            return
        data = {
            "detected": bool(message.detected),
            "stable": bool(message.stable),
            "center_x_px": round(float(message.center_x_px), 1),
            "center_y_px": round(float(message.center_y_px), 1),
            "radius_px": round(float(message.radius_px), 1),
            "visible_arc_deg": round(float(message.visible_arc_deg), 1),
            "fit_rms_px": round(float(message.fit_rms_px), 2),
            "confidence": round(float(message.confidence), 3),
            "process_ms": round(float(message.process_ms), 2),
            "tracking_mode": str(message.tracking_mode),
            "detail": str(message.detail),
        }
        with self._lock:
            if stamp_ns <= getattr(self, "_turntable_stamp_ns", 0):
                return
            self._turntable_stamp_ns = stamp_ns
            self.turntable_state = data
            self.turntable_received_at = now - age_s

    def _on_pickup(self, message: PickupDetection) -> None:
        now = time.monotonic()
        data = {
            "detected": bool(message.detected),
            "ready": bool(message.ready),
            "calibrated": bool(message.calibrated),
            "motion_confirmed": bool(message.motion_confirmed),
            "state": str(message.state),
            "material_count": int(message.material_count),
            "slot_colors": [int(v) for v in message.slot_colors],
            "max_speed_px_s": round(float(message.max_speed_px_s), 1),
            "moving_frames": int(message.moving_frames),
            "low_speed_frames": int(message.low_speed_frames),
            "process_ms": round(float(message.process_ms), 2),
            "detail": str(message.detail),
        }
        with self._lock:
            self.pickup_state = data
            self.pickup_received_at = now

    def _on_rings(self, message: RingStationDetection) -> None:
        now = time.monotonic()
        data = {
            "detected": bool(message.detected),
            "stable": bool(message.stable),
            "calibrated": bool(message.calibrated),
            "within_tolerance": bool(message.within_tolerance),
            "confidence": round(float(message.confidence), 3),
            "station_yaw_deg": round(float(message.station_yaw_deg), 2),
            "angle_error_deg": round(float(message.angle_error_deg), 2),
            "error_x_mm": round(float(message.error_x_mm), 2),
            "error_y_mm": round(float(message.error_y_mm), 2),
            "position_error_mm": round(float(message.position_error_mm), 2),
            "process_ms": round(float(message.process_ms), 2),
            "scope": str(message.scope),
            "detail": str(message.detail),
            "ring_count": len(message.rings),
        }
        with self._lock:
            self.rings_state = data
            self.rings_received_at = now

    def _on_arm_track_tick(self) -> None:
        if not self._arm_track_io_lock.acquire(blocking=False):
            return
        try:
            self._run_arm_track_tick()
        finally:
            self._arm_track_io_lock.release()

    def _run_arm_track_tick(self) -> None:
        auto_home_active = self.arm_auto_home.is_active()
        servo_grab_active = self.chassis_arm_servo.is_active()
        with self._lock:
            now = time.monotonic()
            arm_map = {
                str(k): dict(v)
                for k, v in (self.lower_status.get("arm") or {}).items()
                if isinstance(v, dict)
            }
            gripper_info = dict(self.lower_status.get("gripper") or {})
            gripper_cal = dict(self.lower_status.get("gripper_cal") or {})
            saved_cal = dict(self._saved_gripper_cal)
            estop = self.diagnostic_values.get("emergency_stop") == "True"
            link_ok = (
                now - self.diagnostic_received_at <= HARDWARE_SIGNAL_MAX_AGE_S
                and self.diagnostic_values.get("serial_connected") == "True"
            )
            saved_z_max = (self._saved_arm_cal.get("0") or {}).get("max_limit")
        if link_ok and not self._gripper_id_ensured and not self.tray_cal.is_active():
            try:
                if self.arm_client.service_is_ready():
                    self.arm_client.call_async(
                        self._arm_request({"op": 10, "axis": 0, "target_cmm": 1, "speed": 0})
                    )
                    self._gripper_id_ensured = True
                    self._log("ensured STM32 servo polling ID=1 (gripper)")
            except Exception as exc:
                self._log(f"ensure gripper id warning: {exc}")
        if auto_home_active or self._arm_track_requests:
            self._poll_arm_track_requests(now, arm_map)
        home_cmds = self.arm_auto_home.step(
            arm_map,
            estop,
            link_ok,
            now,
            busy_axes=self._arm_track_requests,
            saved_z_max=saved_z_max,
            external_busy=bool(servo_grab_active),
        )
        for cmd in home_cmds:
            if not self._send_arm_track_request(cmd, now):
                if int(cmd["op"]) == 1:
                    self.arm_auto_home.abort("arm_service_unavailable")
                break
        if self.arm_auto_home.is_active() or home_cmds:
            return
        if (
            link_ok
            and gripper_info.get("online")
            and gripper_cal
            and int(gripper_cal.get("captured_mask") or 0) == 0
            and not gripper_cal.get("active")
            and not self.tray_cal.is_active()
            and saved_cal.get("closed_raw") is not None
            and saved_cal.get("open_raw") is not None
            and "grip" not in self._arm_track_requests
            and (now - self._last_gripper_restore_at) >= 3.0
        ):
            center = saved_cal.get("center_raw")
            if center is None:
                center = round((int(saved_cal["closed_raw"]) + int(saved_cal["open_raw"])) / 2.0)
            self._last_gripper_restore_at = now
            self._send_arm_track_request(
                _pack_gripper_cal_points(7, int(saved_cal["closed_raw"]), int(center), int(saved_cal["open_raw"])),
                now,
            )

        if link_ok and self._saved_arm_cal and (now - self._last_arm_cal_restore_at) >= 3.0:
            for ax_str, saved_ax in self._saved_arm_cal.items():
                info = arm_map.get(ax_str) or {}
                ax_int = int(ax_str)
                if not info or not info.get("homed") or info.get("state_name") != "READY" or ax_int in self._arm_track_requests:
                    continue
                saved_mpr = saved_ax.get("units_per_rev")
                live_mpr = info.get("units_per_rev")
                if saved_mpr is not None and (live_mpr is None or abs(float(live_mpr) - float(saved_mpr)) > 0.05):
                    self._last_arm_cal_restore_at = now
                    self._send_arm_track_request({"op": 12, "axis": ax_int, "target_cmm": int(round(float(saved_mpr) * 100.0))}, now)
                    break
                saved_max = saved_ax.get("max_limit")
                live_max = info.get("max_limit")
                if saved_max is not None and (live_max is None or abs(float(live_max) - float(saved_max)) > 0.15):
                    self._last_arm_cal_restore_at = now
                    self._send_arm_track_request({"op": 13, "axis": ax_int, "target_cmm": int(round(float(saved_max) * 100.0))}, now)
                    break

    def _poll_arm_track_requests(self, now: float, _arm_map: dict) -> None:
        for req_key, (op, _axis, sent_at, future) in list(self._arm_track_requests.items()):
            if not future.done() and now - sent_at < ARM_TRACK_REQUEST_TIMEOUT_S:
                continue
            del self._arm_track_requests[req_key]
            try:
                if not future.done():
                    self.arm_client.remove_pending_request(future)
                    raise RuntimeError("arm service timed out")
                response = future.result()
                if not response.success:
                    raise RuntimeError(response.message)
            except Exception as exc:
                if op == 1 and self.arm_auto_home.is_active():
                    self.arm_auto_home.abort("arm_command_failed")
                self._log(f"arm background key {req_key}, op {op}: {exc}")

    def _send_arm_track_request(self, cmd: dict, now: float) -> bool:
        op = int(cmd["op"])
        axis = int(cmd["axis"])
        req_key = "grip" if op in (9, 20, 24) else axis
        if req_key in self._arm_track_requests:
            return False
        try:
            if not self.arm_client.service_is_ready():
                return False
            future = self.arm_client.call_async(self._arm_request(cmd))
        except Exception as exc:
            self._log(f"arm background key {req_key}, op {op}: {exc}")
            return False
        self._arm_track_requests[req_key] = (op, axis, now, future)
        return True

    @staticmethod
    def _wait_event(future, timeout_s: float) -> bool:
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        return event.wait(timeout_s) and future.done()

    def _call_service(self, client, request, timeout_s: float):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("ROS2 service is unavailable")
        future = client.call_async(request)
        if not self._wait_event(future, timeout_s):
            raise RuntimeError("ROS2 service call timed out")
        result = future.result()
        if result is None:
            raise RuntimeError("ROS2 service returned no response")
        return result

    def _replay_available(self) -> bool:
        return bool(
            not self.mission_startup_scan_enabled
            and not self.mission_wait_for_task_code
            and self.replay_start_client is not None
            and self.replay_start_client.service_is_ready()
            and not self.motion_client.service_is_ready()
        )

    def _start_replay_if_configured(self) -> None:
        if not self._replay_available():
            return
        response = self._call_service(
            self.replay_start_client,
            Trigger.Request(),
            timeout_s=5.0,
        )
        if not response.success:
            raise RuntimeError(
                response.message or "map replay failed to start"
            )
        self._log(response.message or "map replay started")

    def _execution_blocker(self, now: float) -> str:
        if self._replay_available():
            return ""
        if (
            not self.base_pose_valid
            or now - self.base_pose_received_at > HARDWARE_SIGNAL_MAX_AGE_S
        ):
            return "OPS 定位未就绪；仍可规划和预览路线。"
        if now - self.diagnostic_received_at > HARDWARE_SIGNAL_MAX_AGE_S:
            return "等待下位机状态。"
        if self.diagnostic_values.get("motion_ready") != "True":
            return self.diagnostic_values.get("motion_blocker") or "下位机未就绪。"
        return ""

    def _plan_summary(self) -> dict:
        with self._lock:
            path = self.planned_path
            count = len(path.poses) if path is not None else 0
            available = bool(
                count and self.selected_zone and self.mission_status
                and self.mission_status.route_ready
            )
            distance = self._path_length(path) if available else 0.0
            checkpoint_count = len(
                self.mission_document.get("checkpoints", [])
            )
            return {
                "available": available,
                "revision": self.plan_revision,
                "zone": self.selected_zone or None,
                "distance_mm": distance * 1000.0,
                "point_count": count if available else 0,
                "checkpoint_count": checkpoint_count,
            }

    @staticmethod
    def _path_length(path: RosPath | None) -> float:
        if path is None:
            return 0.0
        total = 0.0
        previous = None
        for pose in path.poses:
            point = pose.pose.position
            if previous is not None:
                total += math.hypot(
                    point.x - previous.x, point.y - previous.y
                )
            previous = point
        return total

    def plan_document(self) -> dict:
        with self._lock:
            summary = self._plan_summary()
            if not summary["available"]:
                return summary
            path = self.planned_path
            points = [
                {
                    "x": round(pose.pose.position.x * 1000.0, 1),
                    "y": round(pose.pose.position.y * 1000.0, 1),
                    "yaw": round(math.degrees(_quaternion_yaw(pose.pose)), 2),
                    "speed": 150,
                    "stop": False,
                }
                for pose in path.poses
            ]
            checkpoints = []
            for item in self.mission_document.get("checkpoints", []):
                if item.get("stage") == "RETURN_TO_START":
                    final = points[-1]
                    checkpoint = {
                        "name": f'返回启停区{summary["zone"]}',
                        "x": final["x"], "y": final["y"], "yaw": final["yaw"],
                    }
                else:
                    checkpoint = {
                        "name": str(item.get("name", "")),
                        "x": round(float(item["x"]) * 1000.0, 1),
                        "y": round(float(item["y"]) * 1000.0, 1),
                        "yaw": float(item.get("yaw_deg", 0.0)),
                    }
                checkpoints.append(checkpoint)
        summary.update({"points": points, "checkpoints": checkpoints})
        return summary

    def select_zone(self, zone: int) -> dict:
        if zone not in (1, 2):
            raise ValueError("请选择启停区 1 或 2。")
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("已有规划或启动请求正在处理。")
        try:
            with self._lock:
                previous_revision = self.plan_revision
            request = SelectStartZone.Request()
            request.zone = zone
            response = self._call_service(
                self.select_zone_client, request, timeout_s=38.0
            )
            if not response.success:
                raise RuntimeError(response.message or "路线规划失败。")
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                with self._lock:
                    plan = self._plan_summary()
                    if (
                        plan["available"] and plan["zone"] == zone
                        and plan["revision"] > previous_revision
                    ):
                        return {**self.plan_document(), "message": response.message}
                time.sleep(0.02)
            raise RuntimeError("路线生成后未收到预览数据，请重试。")
        finally:
            self._mission_command_lock.release()

    def start_mission(self, *, zone=None, revision=None) -> dict:
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("已有规划或启动请求正在处理。")
        try:
            return self._submit_mission(zone=zone, revision=revision)
        finally:
            self._mission_command_lock.release()

    def _submit_mission(self, *, zone, revision) -> dict:
        with self._lock:
            summary = self._plan_summary()
            if not summary["available"]:
                raise RuntimeError("请先选择启停区并规划路线。")
            if (
                (zone is not None and int(zone) != summary["zone"])
                or (revision is not None and int(revision) != summary["revision"])
            ):
                raise RuntimeError("预览已更新，请确认新路线后再启动。")
            if self.mission_goal_handle is not None:
                raise RuntimeError("已有任务正在执行。")
            blocker = self._execution_blocker(time.monotonic())
        if blocker:
            raise RuntimeError(blocker)
        if not self.mission_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("mission action server is unavailable")
        goal = RunMission.Goal()
        goal.start_zone = int(summary["zone"])
        goal.perform_startup_scan = self.mission_startup_scan_enabled
        goal.wait_for_task_code = self.mission_wait_for_task_code
        send_future = self.mission_client.send_goal_async(goal)
        if not self._wait_event(send_future, 10.0):
            raise RuntimeError("timed out submitting mission goal")
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("mission goal was rejected")
        try:
            self._start_replay_if_configured()
        except Exception as exc:
            goal_handle.cancel_goal_async()
            raise RuntimeError(f"map replay start failed: {exc}") from exc
        with self._lock:
            self.mission_goal_handle = goal_handle
            self._mission_result_future = goal_handle.get_result_async()
            self.route_id = (self.route_id + 1) & 0xFFFF or 1
            route_id = self.route_id
        self._mission_result_future.add_done_callback(
            self._on_mission_result
        )
        self._log(f"mission started, route #{route_id}")
        return {"route_id": route_id}

    def _on_mission_result(self, future) -> None:
        with self._lock:
            self.mission_goal_handle = None
        try:
            wrapped = future.result()
            if wrapped is not None:
                self._log(
                    f"mission finished: status={wrapped.status} "
                    f"{wrapped.result.message}"
                )
        except Exception as exc:
            self._log(f"mission result error: {exc}")

    def cancel_mission(self) -> bool:
        with self._lock:
            goal_handle = self.mission_goal_handle
        if goal_handle is None:
            return False
        future = goal_handle.cancel_goal_async()
        if not self._wait_event(future, 3.0):
            return False
        return bool(future.result().goals_canceling)

    def set_motion(self, enabled: bool) -> tuple[bool, str]:
        request = SetMotionEnabled.Request()
        request.enabled = bool(enabled)
        response = self._call_service(
            self.motion_client, request, timeout_s=4.0
        )
        with self._lock:
            self.motion_enabled = bool(response.enabled)
        return bool(response.success), str(response.message)

    def publish_velocity(self, body: dict) -> dict:
        enabled = bool(body.get("enabled", True))
        if enabled:
            ok, message = self.set_motion(True)
            if not ok:
                raise RuntimeError(message)
        else:
            try:
                self.set_motion(False)
            except Exception:
                pass
        vx = max(-600.0, min(600.0, float(body.get("vx", 0.0))))
        vy = max(-600.0, min(600.0, float(body.get("vy", 0.0))))
        yaw = max(
            -360000.0,
            min(360000.0, float(body.get("yaw", 0.0))),
        )
        twist = Twist()
        twist.linear.x = vx / 1000.0
        twist.linear.y = vy / 1000.0
        twist.angular.z = math.radians(yaw / 1000.0)
        self.cmd_pub.publish(twist)
        return {"ok": True, "lease_s": 0.35}

    def stop(self, emergency: bool = False) -> dict:
        reason = "emergency_stop" if emergency else "stop"
        self.arm_auto_home.abort(reason)
        self.chassis_arm_servo.stop(reason)
        self._ensure_tray_cal_exited()
        canceled = self.cancel_mission()
        self.cmd_pub.publish(Twist())
        if emergency:
            response = self._call_service(
                self.estop_client, Trigger.Request(), timeout_s=4.0
            )
            if not response.success:
                raise RuntimeError(response.message or "emergency stop failed")
        else:
            try:
                self.set_motion(False)
            except Exception:
                pass
        self._log("emergency stop requested" if emergency else "stop requested")
        return {"ok": True, "mission_canceled": canceled}

    def arm_command(self, body: dict) -> dict:
        with self._arm_track_io_lock:
            op = int(body.get("op", 0))
            axis = int(body.get("axis", 0))
            if op == 8 and axis == 0:
                raise RuntimeError("Z轴为垂直同步带负载，禁止碰撞自动测程以防坠落；请升至最高安全位置后点「当前设为软上限」")
            if op in (9, 20, 21, 22, 23, 24, 25, 26):
                self._ensure_tray_cal_exited()
            if op in {1, 3, 4, 5}:
                self.arm_auto_home.abort("manual_stop" if op == 3 else "manual_recovery")
                self.chassis_arm_servo.stop("manual_stop" if op == 3 else "manual_recovery")
            elif op in {2, 6, 7, 8, 12, 13} and (
                self.chassis_arm_servo.is_active()
                or self.arm_auto_home.is_active()
            ):
                raise RuntimeError("stop tracking or auto-home before moving the arm manually")
            cmd_body = dict(body)
            if op == 2 and axis in (0, 1, 2):
                if int(cmd_body.get("accel", 0)) <= 0:
                    ax_s = str(axis)
                    saved_acc = self._saved_arm_cal.get(ax_s, {}).get("accel_mm_s2")
                    default_acc = DEFAULT_ARM_SMOOTH[ax_s]["accel_mm_s2"]
                    cmd_body["accel"] = int(round(float(saved_acc or default_acc)))
            res = self._send_arm_command(cmd_body)
            if op in (12, 13) and axis in (0, 1, 2):
                val = round(int(body.get("target_cmm", 0)) / 100.0, 2)
                entry = self._saved_arm_cal.setdefault(str(axis), {})
                if op == 13 and 1.0 <= val <= 500.0:
                    entry["max_limit"] = val
                elif op == 12 and 5.0 <= val <= 500.0:
                    entry["units_per_rev"] = val
                self._save_arm_calibration()
            elif op == 2 and axis in (0, 1, 2):
                entry = self._saved_arm_cal.setdefault(str(axis), {})
                dirty = False
                if int(body.get("speed", 0)) > 0:
                    spd_val = max(0.1, min(3276.0, round(int(body["speed"]) / 10.0, 1)))
                    if entry.get("speed_mm_s") != spd_val:
                        entry["speed_mm_s"] = spd_val
                        dirty = True
                if int(body.get("accel", 0)) > 0:
                    acc_val = max(1.0, min(65535.0, round(float(body["accel"]), 1)))
                    if entry.get("accel_mm_s2") != acc_val:
                        entry["accel_mm_s2"] = acc_val
                        dirty = True
                if dirty:
                    self._save_arm_calibration()
            return res

    def set_rotate_limit(self, body: dict) -> dict:
        """写入旋转轴（R）的限位与旋转高度门槛，全部持久化到标定文件。

        body: {"min_z_mm": 75, "min_deg": -180, "max_deg": 330}  字段可选即不改。
        """
        entry = self._saved_arm_cal.setdefault("2", {})
        changed = {}
        if body.get("min_z_mm") is not None:
            v = float(body["min_z_mm"])
            if not 0.0 <= v <= 220.0:
                raise ValueError("旋转高度门槛需在 0~220mm")
            entry["rotate_min_z_mm"] = round(v, 1)
            changed["rotate_min_z_mm"] = round(v, 1)
        if body.get("min_deg") is not None:
            v = float(body["min_deg"])
            if not -720.0 <= v <= 720.0:
                raise ValueError("下限角需在 -720~720°")
            entry["min_limit"] = round(v, 2)
            changed["min_limit"] = round(v, 2)
        if body.get("max_deg") is not None:
            v = float(body["max_deg"])
            if not -720.0 <= v <= 720.0:
                raise ValueError("上限角需在 -720~720°")
            entry["max_limit"] = round(v, 2)
            changed["max_limit"] = round(v, 2)
        lo = entry.get("min_limit"); hi = entry.get("max_limit")
        if lo is not None and hi is not None and float(lo) >= float(hi):
            raise ValueError(f"下限({lo}) 必须小于上限({hi})")
        if changed:
            self._save_arm_calibration()
        # 同步到抓取模块的活动范围（模块自己也会夹一层）
        try:
            kw = {}
            if entry.get("min_limit") is not None:
                kw["r_min_deg"] = float(entry["min_limit"])
            if entry.get("max_limit") is not None:
                kw["r_max_deg"] = float(entry["max_limit"])
            if kw:
                self.chassis_arm_servo.configure(**kw)
        except Exception:
            pass
        return {
            "ok": True,
            "changed": changed,
            "rotate_min_z_mm": entry.get("rotate_min_z_mm", 75.0),
            "min_deg": entry.get("min_limit"),
            "max_deg": entry.get("max_limit"),
        }

    def set_arm_speed(self, body: dict) -> dict:
        """Persist manual speed (mm/s or deg/s) and damping accel for an arm axis without moving motors."""
        axis = int(body.get("axis", -1))
        if axis not in (0, 1, 2):
            raise ValueError(f"invalid arm axis: {axis!r}")
        raw_spd = body.get("speed_mm_s", body.get("speed"))
        raw_acc = body.get("accel_mm_s2", body.get("accel"))
        if raw_spd is None and raw_acc is None:
            raise ValueError("speed_mm_s or accel_mm_s2 is required")
        spd_val: float | None = None
        acc_val: float | None = None
        if raw_spd is not None:
            spd = float(raw_spd)
            if not math.isfinite(spd) or spd <= 0.0 or spd > 3276.0:
                raise ValueError(f"speed_mm_s must be in 0.1..3276.0, got {spd!r}")
            spd_val = round(spd, 1)
        if raw_acc is not None:
            acc = float(raw_acc)
            if not math.isfinite(acc) or acc <= 0.0 or acc > 65535.0:
                raise ValueError(f"accel_mm_s2 must be in 1.0..65535.0, got {acc!r}")
            acc_val = round(acc, 1)
        with self._arm_track_io_lock:
            entry = self._saved_arm_cal.setdefault(str(axis), {})
            if spd_val is not None:
                entry["speed_mm_s"] = spd_val
            if acc_val is not None:
                entry["accel_mm_s2"] = acc_val
            self._save_arm_calibration()
        self._log(f"arm axis={axis} saved speed={entry.get('speed_mm_s')} accel={entry.get('accel_mm_s2')}")
        return {
            "ok": True,
            "axis": axis,
            "speed_mm_s": entry.get("speed_mm_s"),
            "accel_mm_s2": entry.get("accel_mm_s2"),
            "arm_cal_saved": {k: dict(v) for k, v in self._saved_arm_cal.items()},
        }

    def arm_move_xzr(self, body: dict) -> dict:
        """Move any subset of X, Z, R axes concurrently while honoring Z>=75mm rotate interlock."""
        axis_map = (("z", 0, "z_speed", "z_accel"), ("x", 1, "x_speed", "x_accel"), ("r", 2, "r_speed", "r_accel"))
        targets: dict[str, float] = {}
        speeds: dict[str, int] = {}
        accels: dict[str, int] = {}
        with self._arm_track_io_lock:
            if (
                self.chassis_arm_servo.is_active()
                or self.arm_auto_home.is_active()
            ):
                raise RuntimeError("stop tracking or auto-home before moving the arm manually")

            arm_state = self._static_read_arm_state()
            cur_z = float((arm_state.get("0") or {}).get("pos") or 0.0)
            for name, ax_id, spd_k, acc_k in axis_map:
                if body.get(name) is None or str(body.get(name)).strip() == "":
                    continue
                val = float(body[name])
                if not math.isfinite(val):
                    raise ValueError(f"invalid target for {name}: {body[name]!r}")
                targets[name] = val
                ax_s = str(ax_id)
                saved = self._saved_arm_cal.get(ax_s, {})
                dflt = DEFAULT_ARM_SMOOTH[ax_s]
                raw_spd = body.get(spd_k)
                spd_0p1 = int(round(float(raw_spd) * 10.0)) if raw_spd is not None else int(round(float(saved.get("speed_mm_s") or dflt["speed_mm_s"]) * 10.0))
                raw_acc = body.get(acc_k)
                acc_val = int(round(float(raw_acc))) if raw_acc is not None else int(round(float(saved.get("accel_mm_s2") or dflt["accel_mm_s2"])))
                speeds[name] = max(1, min(32767, spd_0p1))
                accels[name] = max(1, min(65535, acc_val))

            if not targets:
                raise ValueError("请至少填写 X、Z、R 中的一个目标值")
            _zgate = float((self._saved_arm_cal.get("2") or {}).get("rotate_min_z_mm") or 75.0)
            if "r" in targets and cur_z < (_zgate - 0.5):
                if "z" not in targets or targets["z"] < _zgate:
                    raise RuntimeError(
                        f"Z < {_zgate:.0f}mm 时禁止旋转 R 轴，请同时把目标 Z 设到 ≥ {_zgate:.0f}mm")

            sent: dict[str, float] = {}
            for name, ax_id, _sk, _ak in axis_map:
                if name == "r" or name not in targets:
                    continue
                self._send_arm_command({
                    "op": 2,
                    "axis": ax_id,
                    "target_cmm": int(round(targets[name] * 100.0)),
                    "speed": speeds[name],
                    "accel": accels[name],
                })
                sent[name] = targets[name]

            if "r" in targets:
                if cur_z < (_zgate - 0.5):
                    deadline = time.monotonic() + 4.0
                    while time.monotonic() < deadline:
                        if self._static_is_estop():
                            raise RuntimeError("emergency_stop")
                        z_live = float((self._static_read_arm_state().get("0") or {}).get("pos") or 0.0)
                        if z_live >= _zgate + 0.5:
                            break
                        time.sleep(0.04)
                self._send_arm_command({
                    "op": 2,
                    "axis": 2,
                    "target_cmm": int(round(targets["r"] * 100.0)),
                    "speed": speeds["r"],
                    "accel": accels["r"],
                })
                sent["r"] = targets["r"]

        self._log(f"arm_move_xzr sent={sent}")
        return {"ok": True, "sent": sent}

    @staticmethod
    def _arm_request(body: dict):
        request = ArmCommand.Request()
        request.op = int(body.get("op", 0))
        request.axis = int(body.get("axis", 0))
        request.target_cmm = int(body.get("target_cmm", 0))
        request.speed = int(body.get("speed", 0))
        request.accel = int(body.get("accel", 0))
        request.goal = int(body.get("goal", 0))
        return request

    def _apply_rotate_guard(self, body: dict) -> dict:
        """R 轴旋转守卫：限位夹取 + 最低高度联锁。

        放在 _send_arm_command 里是因为它是所有臂指令的唯一出口——网页手动、
        arm_move_xzr、抓取模块全走这里，只有这样限位才真的管得住。
        """
        out = dict(body)
        lim = self._saved_arm_cal.get("2") or {}
        z_gate = lim.get("rotate_min_z_mm")
        z_gate = 75.0 if z_gate is None else float(z_gate)
        z_now = float((self._static_read_arm_state().get("0") or {}).get("pos") or 0.0)
        if z_gate > 0.0 and z_now < z_gate - 0.5:
            raise RuntimeError(
                f"R 轴旋转需要 Z>={z_gate:.0f}mm（当前 Z={z_now:.1f}mm），请先抬升")
        tgt = float(out.get("target_cmm", 0)) / 100.0
        lo = lim.get("min_limit"); hi = lim.get("max_limit")
        clamped = None
        if hi is not None and tgt > float(hi):
            tgt = float(hi); clamped = tgt
        if lo is not None and tgt < float(lo):
            tgt = float(lo); clamped = tgt
        if clamped is not None:
            out["target_cmm"] = int(round(tgt * 100.0))
            out["clamped_to"] = round(tgt, 2)
        return out

    def _send_arm_command(self, body: dict) -> dict:
        if int(body.get("op", 0)) == 2 and int(body.get("axis", 0)) == 2:
            body = self._apply_rotate_guard(body)
        response = self._call_service(
            self.arm_client, self._arm_request(body), timeout_s=4.0
        )
        if not response.success:
            raise RuntimeError(response.message)
        return {"ok": True, "message": response.message}

    def _load_arm_calibration(self) -> None:
        try:
            if not ARM_CAL_FILE.exists():
                return
            data = json.loads(ARM_CAL_FILE.read_text(encoding="utf-8"))
        except Exception as exc:
            self._log(f"failed loading arm_calibration.json: {exc}")
            return
        grip = data.get("gripper") or {}
        for key in ("closed_raw", "center_raw", "open_raw"):
            val = grip.get(key)
            if val is not None and 0 <= int(val) <= 4095:
                self._saved_gripper_cal[key] = int(val)
        if grip.get("speed") is not None and 0 <= int(grip["speed"]) <= 4095:
            self._saved_gripper_cal["speed"] = int(grip["speed"])
        arm_limits = data.get("arm_limits") or {}
        if isinstance(arm_limits, dict):
            for ax in ("0", "1", "2"):
                item = arm_limits.get(ax)
                if isinstance(item, dict):
                    parsed = {}
                    if item.get("max_limit") is not None and 1.0 <= float(item["max_limit"]) <= 500.0:
                        parsed["max_limit"] = round(float(item["max_limit"]), 2)
                    if item.get("units_per_rev") is not None and 5.0 <= float(item["units_per_rev"]) <= 500.0:
                        parsed["units_per_rev"] = round(float(item["units_per_rev"]), 2)
                    if item.get("speed_mm_s") is not None and 0.1 <= float(item["speed_mm_s"]) <= 3276.0:
                        parsed["speed_mm_s"] = round(float(item["speed_mm_s"]), 1)
                    if item.get("accel_mm_s2") is not None and 1.0 <= float(item["accel_mm_s2"]) <= 65535.0:
                        parsed["accel_mm_s2"] = round(float(item["accel_mm_s2"]), 1)
                    if parsed:
                        self._saved_arm_cal[ax] = parsed
        r_cal = self._saved_arm_cal.setdefault("2", {})
        if r_cal.get("max_limit") is None or float(r_cal["max_limit"]) <= 180.5:
            r_cal["max_limit"] = 360.0
        for ax, dflt in DEFAULT_ARM_SMOOTH.items():
            entry = self._saved_arm_cal.setdefault(ax, {})
            entry.setdefault("speed_mm_s", dflt["speed_mm_s"])
            entry.setdefault("accel_mm_s2", dflt["accel_mm_s2"])
        grab_cfg = data.get("turntable_grab")
        if isinstance(grab_cfg, dict):
            tu = grab_cfg.get("target_u")
            tv = grab_cfg.get("target_v")
            if tu is not None and tv is not None:
                self._legacy_target_uv = (float(tu), float(tv))
            if grab_cfg.get("polar_l0_mm") is not None:
                self._legacy_kinematics["polar_l0_mm"] = float(grab_cfg["polar_l0_mm"])
            if grab_cfg.get("sign_r") is not None:
                self._legacy_kinematics["sign_r"] = -1.0 if float(grab_cfg["sign_r"]) < 0.0 else 1.0
        auto_home_cfg = data.get("arm_auto_home")
        if isinstance(auto_home_cfg, dict) and auto_home_cfg:
            try:
                self.arm_auto_home.configure(**auto_home_cfg)
            except Exception as exc:
                self._log(f"ignored saved arm_auto_home config: {exc}")

    def _save_arm_calibration(self) -> None:
        payload = {
            "gripper": dict(self._saved_gripper_cal),
            "arm_limits": {k: dict(v) for k, v in self._saved_arm_cal.items()},
            "arm_auto_home": self.arm_auto_home.export_config(),
        }
        try:
            ARM_CAL_FILE.parent.mkdir(parents=True, exist_ok=True)
            tmp = ARM_CAL_FILE.with_suffix(".tmp")
            tmp.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
            tmp.replace(ARM_CAL_FILE)
        except Exception as exc:
            self._log(f"failed saving arm_calibration.json: {exc}")

    @staticmethod
    def _resolve_cal_slot(point) -> int:
        slots = {"closed": 0, "0": 0, 0: 0, "center": 1, "1": 1, 1: 1, "open": 2, "2": 2, 2: 2}
        if isinstance(point, str):
            key = point.strip().lower()
        else:
            key = point
        if key not in slots:
            raise ValueError(f"invalid gripper slot: {point!r}")
        return slots[key]

    def gripper_cal_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        if action not in ("status", "set_speed"):
            self._ensure_tray_cal_exited()
        if action == "set_speed":
            speed = max(0, min(4095, int(body.get("speed", self._saved_gripper_cal.get("speed", 400)))))
            self._saved_gripper_cal["speed"] = speed
            self._save_arm_calibration()
            self._log(f"gripper speed saved: {speed}")
        elif action == "enter":
            self._send_arm_command({"op": 21, "axis": 0})
            time.sleep(0.06)
            self._send_arm_command({"op": 26, "axis": 0})
            self._log("gripper calibration entered (torque released)")
        elif action == "exit":
            self._send_arm_command({"op": 22, "axis": 0})
            self._log("gripper calibration exited")
        elif action == "torque":
            en = 1 if body.get("enabled", True) else 0
            self._send_arm_command({"op": 26, "axis": en})
        elif action == "set_midpoint":
            self._send_arm_command({"op": 21, "axis": 0})
            time.sleep(0.06)
            self._send_arm_command({"op": 26, "axis": 2})
            keep_spd = self._saved_gripper_cal.get("speed", 400)
            self._saved_gripper_cal = {"closed_raw": None, "center_raw": None, "open_raw": None, "speed": keep_spd}
            self._save_arm_calibration()
            self._log("gripper hardware midpoint calibrated to 2048")
        elif action == "capture":
            slot = self._resolve_cal_slot(body.get("point"))
            with self._lock:
                g = dict(self.lower_status.get("gripper") or {})
                gc = dict(self.lower_status.get("gripper_cal") or {})
            raw_pos = gc.get("current_raw") if gc.get("current_raw") is not None else g.get("pos")
            if raw_pos is not None and int(raw_pos) > 4095:
                raise ValueError(
                    f"当前舵机编码器已跨零（原始值 {raw_pos} / 负值 {_signed_servo_pos(int(raw_pos))}），"
                    "请先掰到半开位置点击「舵机置中(2048)」，再记录闭合与张开"
                )
            self._send_arm_command({"op": 23, "axis": slot})
            if raw_pos is not None:
                key_name = ("closed_raw", "center_raw", "open_raw")[slot]
                self._saved_gripper_cal[key_name] = int(raw_pos)
                c = self._saved_gripper_cal.get("closed_raw")
                o = self._saved_gripper_cal.get("open_raw")
                m = self._saved_gripper_cal.get("center_raw")
                if c is not None and o is not None:
                    between = (c < m < o or o < m < c) if m is not None else False
                    if not between:
                        m = round((int(c) + int(o)) / 2.0)
                        self._saved_gripper_cal["center_raw"] = m
                    time.sleep(0.04)
                    self._send_arm_command(_pack_gripper_cal_points(7, int(c), int(m), int(o)))
                self._save_arm_calibration()
            self._log(f"gripper calibration captured slot={slot} raw={raw_pos}")
        elif action == "apply":
            slot = self._resolve_cal_slot(body.get("point"))
            default_spd = self._saved_gripper_cal.get("speed")
            if default_spd is None:
                default_spd = self.chassis_arm_servo.config.grip_speed
            speed = max(0, min(4095, int(body.get("speed", default_spd))))
            if body.get("speed") is not None and self._saved_gripper_cal.get("speed") != speed:
                self._saved_gripper_cal["speed"] = speed
                self._save_arm_calibration()
            with self._lock:
                gc = dict(self.lower_status.get("gripper_cal") or {})
            if not (int(gc.get("captured_mask") or 0) & (1 << slot)):
                c = self._saved_gripper_cal.get("closed_raw")
                o = self._saved_gripper_cal.get("open_raw")
                m = self._saved_gripper_cal.get("center_raw")
                if c is not None and o is not None:
                    m = round((int(c) + int(o)) / 2.0) if m is None else m
                    self._send_arm_command(_pack_gripper_cal_points(7, int(c), int(m), int(o)))
                    time.sleep(0.05)
            self._send_arm_command({"op": 20, "axis": slot, "speed": speed})
        elif action == "clear":
            self._send_arm_command({"op": 25, "axis": 0})
            keep_spd = self._saved_gripper_cal.get("speed", 400)
            self._saved_gripper_cal = {"closed_raw": None, "center_raw": None, "open_raw": None, "speed": keep_spd}
            self._save_arm_calibration()
            self._log("gripper calibration cleared")
        elif action != "status":
            raise ValueError(f"unsupported gripper_cal action: {action!r}")
        with self._lock:
            return {
                "ok": True,
                "gripper": dict(self.lower_status.get("gripper") or {}),
                "gripper_cal": dict(self.lower_status.get("gripper_cal") or {}),
                "gripper_cal_saved": dict(self._saved_gripper_cal),
            }

    def arm_auto_home_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        overrides = {
            k: v for k, v in body.items()
            if k not in ("action", "force_all")
        }
        if action == "start":
            self._ensure_tray_cal_exited()
            self.chassis_arm_servo.stop("switched_to_auto_home")
            with self._arm_track_io_lock:
                st = self.arm_auto_home.start_manual(
                    time.monotonic(),
                    force_all=bool(body.get("force_all", True)),
                )
            self._log("arm auto_home started manually")
            return {"ok": True, "arm_auto_home": st}
        if action == "stop":
            with self._arm_track_io_lock:
                st = self.arm_auto_home.abort("user_stop")
            self._log("arm auto_home aborted")
            return {"ok": True, "arm_auto_home": st}
        if action == "config":
            with self._arm_track_io_lock:
                st = self.arm_auto_home.configure(**overrides)
                self._save_arm_calibration()
            return {"ok": True, "arm_auto_home": st}
        if action == "status":
            return {"ok": True, "arm_auto_home": self.arm_auto_home.status()}
        raise ValueError(f"unsupported arm_auto_home action: {action!r}")

    def set_task_progress(self, body: dict) -> dict:
        with self._lock:
            current = dict(self.task_progress)
        values = {}
        for key in ("grab_ok", "place_ok", "grab_total", "place_total"):
            values[key] = max(0, int(body.get(key, current[key])))
        message = TaskProgress()
        message.header.stamp = self.get_clock().now().to_msg()
        message.grab_ok = values["grab_ok"]
        message.place_ok = values["place_ok"]
        message.grab_total = values["grab_total"]
        message.place_total = values["place_total"]
        message.source = str(body.get("source", "ui"))
        self.task_progress_pub.publish(message)
        with self._lock:
            self.task_progress = {**values, "source": message.source}
            snapshot = dict(self.task_progress)
        return {"ok": True, "task_progress": snapshot}

    def set_vision_mode(self, body: dict) -> dict:
        mode = str(body.get("mode", "")).strip()
        if not mode:
            raise ValueError("missing vision mode")
        reset_history = bool(body.get("reset_history", True))
        request = SetVisionMode.Request()
        request.mode = mode
        request.reset_history = reset_history
        response = self._call_service(
            self.vision_mode_client, request, timeout_s=4.0
        )
        if not response.success:
            raise RuntimeError(response.message or f"mode rejected: {mode}")
        with self._lock:
            self.vision_mode = str(response.active_mode or mode)
            if reset_history:
                self.materials = []
                self.turntable_state = None
                self.pickup_state = None
                self.rings_state = None
        self._log(f"vision mode -> {response.active_mode}")
        return {
            "ok": True,
            "mode": str(response.active_mode),
            "message": str(response.message),
        }

    def _read_workcell_doc(self) -> dict:
        doc = json.loads(json.dumps(DEFAULT_WORKCELL_POSES))
        if WORKCELL_POSES_FILE.is_file():
            raw = json.loads(WORKCELL_POSES_FILE.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                for section in ("travel", "turntable_view", "height_model", "tray_turntable"):
                    if isinstance(raw.get(section), dict):
                        doc[section].update(raw[section])
                for key in ("turntable_slots", "tray_slots", "ring_slots", "look_and_move", "static_pick_tray", "chassis_arm_servo"):
                    if key in raw:
                        doc[key] = raw[key]
                for key in raw:
                    if key not in doc:
                        doc[key] = raw[key]
        return doc

    def get_workcell_poses(self) -> dict:
        doc = self._read_workcell_doc()
        return {"ok": True, "path": str(WORKCELL_POSES_FILE), "poses": doc}

    def save_workcell_poses(self, body: dict) -> dict:
        doc = self._read_workcell_doc()
        src = body.get("poses") if isinstance(body.get("poses"), dict) else body
        if not isinstance(src, dict):
            raise ValueError("invalid workcell payload")
        for section in ("height_model", "tray_turntable", "travel", "turntable_view"):
            if isinstance(src.get(section), dict):
                doc[section].update(src[section])
        for key in ("turntable_slots", "tray_slots", "ring_slots", "look_and_move"):
            if isinstance(src.get(key), dict):
                doc[key] = src[key]
        if isinstance(src.get("static_pick_tray"), dict):
            cur_sp = dict(doc.get("static_pick_tray") or {})
            cur_sp.update(src["static_pick_tray"])
            doc["static_pick_tray"] = cur_sp
        if isinstance(src.get("chassis_arm_servo"), dict):
            cur_cas = dict(doc.get("chassis_arm_servo") or {})
            cur_cas.update(src["chassis_arm_servo"])
            doc["chassis_arm_servo"] = cur_cas
        WORKCELL_POSES_FILE.parent.mkdir(parents=True, exist_ok=True)
        tmp = WORKCELL_POSES_FILE.with_suffix(".tmp")
        tmp.write_text(json.dumps(doc, indent=2, sort_keys=True, ensure_ascii=False), encoding="utf-8")
        tmp.replace(WORKCELL_POSES_FILE)
        self._log("saved workcell_poses.json")
        return {"ok": True, "path": str(WORKCELL_POSES_FILE), "poses": doc}

    def _static_read_arm_state(self) -> dict:
        with self._lock:
            return {
                str(k): dict(v)
                for k, v in (self.lower_status.get("arm") or {}).items()
                if isinstance(v, dict)
            }

    def _static_read_gripper_state(self) -> dict:
        with self._lock:
            grip = dict(self.lower_status.get("gripper") or {})
            cal = dict(self.lower_status.get("gripper_cal") or {})
            opened = cal.get("open_raw", self._saved_gripper_cal.get("open_raw"))
            grip["open_reached"] = (opened is not None and grip.get("pos") is not None
                                    and abs(int(grip["pos"])-int(opened)) <= 35)
            return grip

    def _static_is_estop(self) -> bool:
        with self._lock:
            return self.diagnostic_values.get("emergency_stop") == "True"

    def _static_read_materials(self) -> tuple[list[dict], float | None]:
        with self._lock:
            return list(self.materials), self.materials_received_at

    def _static_move_axis(
        self,
        axis: int,
        target: float,
        speed: int,
        accel: int,
        tol: float,
        timeout_s: float,
        cancel_ev: threading.Event,
    ) -> float:
        ax = int(axis)
        self._send_arm_command({
            "op": 2,
            "axis": ax,
            "target_cmm": int(round(float(target) * 100.0)),
            "speed": int(speed),
            "accel": int(accel),
        })
        ax_key = str(ax)
        t0 = time.monotonic()
        while time.monotonic() - t0 < float(timeout_s):
            if cancel_ev.is_set():
                raise RuntimeError("user_stop")
            if self._static_is_estop():
                raise RuntimeError("emergency_stop")
            info = self._static_read_arm_state().get(ax_key) or {}
            sname = str(info.get("state_name") or "")
            if sname in ("FAULT", "TIMEOUT") or info.get("fault") or info.get("bus_faulted"):
                raise RuntimeError(f"axis_{ax_key}_{sname.lower() or 'fault'}")
            if sname == "READY" and not info.get("moving", False):
                pos = float(info.get("pos") or 0.0)
                if abs(pos - float(target)) <= float(tol):
                    return pos
            time.sleep(0.05)
        raise RuntimeError(f"axis_{ax_key}_move_timeout")

    def _static_move_xr(
        self,
        x_target: float,
        r_target: float,
        speed_x: int,
        accel_x: int,
        speed_r: int,
        accel_r: int,
        cancel_ev: threading.Event,
    ) -> tuple[float, float]:
        arm = self._static_read_arm_state()
        z_pos = float((arm.get("0") or {}).get("pos") or 0.0)
        if z_pos < (Z_ROTATE_SAFE_MIN_MM - 0.5):
            raise RuntimeError(f"z_below_rotate_safe_height ({z_pos:.2f}mm < {Z_ROTATE_SAFE_MIN_MM}mm)")
        self._send_arm_command({
            "op": 2,
            "axis": 1,
            "target_cmm": int(round(float(x_target) * 100.0)),
            "speed": int(speed_x),
            "accel": int(accel_x),
        })
        self._send_arm_command({
            "op": 2,
            "axis": 2,
            "target_cmm": int(round(float(r_target) * 100.0)),
            "speed": int(speed_r),
            "accel": int(accel_r),
        })
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            if cancel_ev.is_set():
                raise RuntimeError("user_stop")
            if self._static_is_estop():
                raise RuntimeError("emergency_stop")
            arm_now = self._static_read_arm_state()
            x_info = arm_now.get("1") or {}
            r_info = arm_now.get("2") or {}
            for key, info in (("1", x_info), ("2", r_info)):
                sname = str(info.get("state_name") or "")
                if sname in ("FAULT", "TIMEOUT") or info.get("fault") or info.get("bus_faulted"):
                    raise RuntimeError(f"axis_{key}_{sname.lower() or 'fault'}")
            x_ready = str(x_info.get("state_name") or "") == "READY" and not x_info.get("moving", False)
            r_ready = str(r_info.get("state_name") or "") == "READY" and not r_info.get("moving", False)
            x_pos = float(x_info.get("pos") or 0.0)
            r_pos = float(r_info.get("pos") or 0.0)
            if x_ready and r_ready and abs(x_pos - float(x_target)) <= 1.2 and abs(r_pos - float(r_target)) <= 1.2:
                return x_pos, r_pos
            time.sleep(0.05)
        raise RuntimeError("xr_move_timeout")

    def _static_move_xzr(
        self,
        x_target: float,
        z_target: float,
        r_target: float,
        speed_x: int,
        accel_x: int,
        speed_z: int,
        accel_z: int,
        speed_r: int,
        accel_r: int,
        cancel_ev: threading.Event,
    ) -> tuple[float, float, float]:
        """Start X, Z, R together; if Z starts below 75mm, start Z+X at once and fire R when Z>=75.5mm."""
        z_tgt = max(Z_ROTATE_SAFE_MIN_MM, float(z_target))
        arm0 = self._static_read_arm_state()
        cur_z = float((arm0.get("0") or {}).get("pos") or 0.0)
        self._send_arm_command({
            "op": 2,
            "axis": 0,
            "target_cmm": int(round(z_tgt * 100.0)),
            "speed": int(speed_z),
            "accel": int(accel_z),
        })
        self._send_arm_command({
            "op": 2,
            "axis": 1,
            "target_cmm": int(round(float(x_target) * 100.0)),
            "speed": int(speed_x),
            "accel": int(accel_x),
        })
        r_sent = False
        if cur_z >= (Z_ROTATE_SAFE_MIN_MM - 0.5):
            self._send_arm_command({
                "op": 2,
                "axis": 2,
                "target_cmm": int(round(float(r_target) * 100.0)),
                "speed": int(speed_r),
                "accel": int(accel_r),
            })
            r_sent = True

        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            if cancel_ev.is_set():
                raise RuntimeError("user_stop")
            if self._static_is_estop():
                raise RuntimeError("emergency_stop")
            arm_now = self._static_read_arm_state()
            z_info = arm_now.get("0") or {}
            x_info = arm_now.get("1") or {}
            r_info = arm_now.get("2") or {}
            for key, info in (("0", z_info), ("1", x_info), ("2", r_info)):
                sname = str(info.get("state_name") or "")
                if sname in ("FAULT", "TIMEOUT") or info.get("fault") or info.get("bus_faulted"):
                    raise RuntimeError(f"axis_{key}_{sname.lower() or 'fault'}")
            z_pos = float(z_info.get("pos") or 0.0)
            if not r_sent and z_pos >= (Z_ROTATE_SAFE_MIN_MM + 0.5):
                self._send_arm_command({
                    "op": 2,
                    "axis": 2,
                    "target_cmm": int(round(float(r_target) * 100.0)),
                    "speed": int(speed_r),
                    "accel": int(accel_r),
                })
                r_sent = True
            z_ready = str(z_info.get("state_name") or "") == "READY" and not z_info.get("moving", False)
            x_ready = str(x_info.get("state_name") or "") == "READY" and not x_info.get("moving", False)
            r_ready = str(r_info.get("state_name") or "") == "READY" and not r_info.get("moving", False)
            x_pos = float(x_info.get("pos") or 0.0)
            r_pos = float(r_info.get("pos") or 0.0)
            if (
                r_sent and z_ready and x_ready and r_ready
                and abs(z_pos - z_tgt) <= 1.2
                and abs(x_pos - float(x_target)) <= 1.2
                and abs(r_pos - float(r_target)) <= 1.2
            ):
                return x_pos, z_pos, r_pos
            time.sleep(0.05)
        raise RuntimeError("xzr_move_timeout")

    def _static_move_gripper(self, action: str, speed: int) -> None:
        slot = {"closed": 0, "center": 1, "open": 2}.get(str(action).strip().lower())
        if slot is None:
            raise ValueError(f"invalid gripper action: {action!r}")
        spd = max(100, min(4095, int(speed)))
        with self._lock:
            gc = dict(self.lower_status.get("gripper_cal") or {})
        mask = int(gc.get("captured_mask") or 0)
        c = self._saved_gripper_cal.get("closed_raw")
        o = self._saved_gripper_cal.get("open_raw")
        m = self._saved_gripper_cal.get("center_raw")
        if (mask & (1 << slot)):
            self._send_arm_command({"op": 20, "axis": slot, "speed": spd})
        elif c is not None and o is not None:
            m_val = round((int(c) + int(o)) / 2.0) if m is None else int(m)
            self._send_arm_command(_pack_gripper_cal_points(7, int(c), m_val, int(o)))
            time.sleep(0.05)
            self._send_arm_command({"op": 20, "axis": slot, "speed": spd})
        else:
            fallback = 3700 if slot == 2 else 350
            self._send_arm_command({"op": 9, "axis": 0, "target_cmm": fallback, "speed": spd})

        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.2:
            if self._static_is_estop():
                raise RuntimeError("emergency_stop")
            grp = self._static_read_gripper_state()
            elapsed = time.monotonic() - t0
            if elapsed >= 0.22 and grp and grp.get("moving") is False:
                return
            if elapsed >= 0.45:
                return
            time.sleep(0.04)

    def _static_stop_arm_axes(self) -> None:
        for ax in (0, 1, 2):
            try:
                self._send_arm_command({"op": 3, "axis": ax})
            except Exception:
                pass

    def _read_saved_arm_tuning(self) -> dict[str, dict[str, float]]:
        return {str(k): dict(v) for k, v in list(self._saved_arm_cal.items()) if isinstance(v, dict)}

    def _init_chassis_arm_servo(self) -> None:
        self.chassis_arm_servo = ChassisArmServoRunner(
            read_arm_state=self._static_read_arm_state,
            read_gripper_state=self._static_read_gripper_state,
            is_estop=self._static_is_estop,
            read_materials=self._servo_read_materials,
            read_turntable=self._servo_read_turntable,
            read_odom_pose=self._servo_read_odom_pose,
            set_vision_mode=lambda mode, reset: self.set_vision_mode(
                {"mode": mode, "reset_history": reset}
            ),
            set_motion_enabled=self.set_motion,
            publish_cmd_vel=self._servo_publish_cmd_vel,
            send_arm_cmd=self._send_arm_command,
            move_axis=self._static_move_axis,
            move_xzr=self._static_move_xzr,
            move_gripper=self._static_move_gripper,
            rotate_tray_slot=lambda slot, speed=None: self.tray_command(
                {"action": "move", "slot": int(slot), **({"speed": int(speed)} if speed is not None else {})}
            ),
            stop_arm_axes=self._static_stop_arm_axes,
            read_chassis_stopped=self._servo_chassis_stopped,
            read_arm_tuning=self._read_saved_arm_tuning,
            log_fn=self._log,
        )
        doc = self._read_workcell_doc()
        tt_doc = doc.get("tray_turntable") or {}
        tt_load = tt_doc.get("load_pose") or {}
        tt_view = doc.get("turntable_view") or {}
        legacy_sp = doc.get("static_pick_tray") or {}
        saved = dict(doc.get("chassis_arm_servo") or {})
        merged: dict = {}
        if tt_load:
            merged["tray_x_mm"] = float(tt_load.get("x", 20.0))
            merged["tray_r_deg"] = float(tt_load.get("r", -85.0))
        if tt_doc.get("speed") is not None:
            merged["tray_speed"] = int(tt_doc["speed"])
        if tt_view:
            if tt_view.get("x") is not None:
                merged["observe_x_mm"] = float(tt_view["x"])
            if tt_view.get("r") is not None:
                merged["observe_r_deg"] = float(tt_view["r"])
            if tt_view.get("z") is not None:
                merged["observe_z_mm"] = float(tt_view["z"])
        if self._legacy_target_uv is not None:
            merged["target_u"], merged["target_v"] = self._legacy_target_uv
        for k, v in self._legacy_kinematics.items():
            merged[k] = v
        if isinstance(legacy_sp, dict) and legacy_sp:
            for k in (
                "safe_z_mm", "grab_z_mm", "observe_x_mm", "observe_r_deg", "observe_z_mm", "use_observe_pose",
                "tray_x_mm", "tray_r_deg", "tray_place_z_mm", "tray_pose_taught", "tray_speed", "grip_speed",
            ):
                if k in legacy_sp and legacy_sp[k] is not None:
                    merged[k] = legacy_sp[k]
        merged.update(saved)
        if isinstance(legacy_sp, dict) and legacy_sp.get("tray_pose_taught") and not saved.get("tray_pose_taught"):
            for k in ("tray_x_mm", "tray_r_deg", "tray_place_z_mm", "tray_pose_taught"):
                if k in legacy_sp:
                    merged[k] = legacy_sp[k]
        if isinstance(legacy_sp, dict) and legacy_sp.get("observe_r_deg") is not None and "observe_r_deg" not in saved:
            for k in ("observe_x_mm", "observe_r_deg", "observe_z_mm", "use_observe_pose"):
                if k in legacy_sp and legacy_sp[k] is not None:
                    merged[k] = legacy_sp[k]
        if self._legacy_target_uv is not None and "target_u" not in saved:
            merged["target_u"], merged["target_v"] = self._legacy_target_uv
        for k, v in self._legacy_kinematics.items():
            if k not in saved:
                merged[k] = v
        if merged:
            self.chassis_arm_servo.configure(**merged)

    def _servo_read_materials(self) -> tuple[list[dict], float | None]:
        with self._lock:
            ts = self.materials_captured_at if self.materials_captured_at is not None else self.materials_received_at
            return list(self.materials), ts

    def _servo_read_turntable(self) -> tuple[dict | None, float | None]:
        with self._lock:
            tt = dict(self.turntable_state) if self.turntable_state else None
            return tt, self.turntable_received_at

    def _servo_read_odom_pose(self) -> tuple[float, float, float] | None:
        with self._lock:
            if time.monotonic() - self.odom_received_at > 0.15:
                return None
        pose = self._current_odom_pose()
        if pose is None:
            return None
        return (pose.x * 1000.0, pose.y * 1000.0, math.degrees(pose.yaw))

    def _servo_chassis_stopped(self):
        with self._lock:
            if self.odom is None or time.monotonic()-self.odom_received_at > 0.15:
                return False
            v = self.odom.twist.twist
            d = self.diagnostic_values
            try:
                wheel_ok = (int(d.get("actual_valid_mask", 0)) == 15
                            and float(d.get("status_age_s", 1e9)) < 0.25
                            and max(abs(int(x)) for x in d["actual_rpm_x10"].split(",")) <= 10)
            except (ValueError, KeyError):
                return False
            return (wheel_ok and math.hypot(v.linear.x, v.linear.y) <= 0.003
                    and abs(v.angular.z) <= math.radians(1))

    def _servo_publish_cmd_vel(self, vx_mm_s: float, vy_mm_s: float, wz_deg_s: float) -> None:
        twist = Twist()
        vx = float(vx_mm_s)
        vy = float(vy_mm_s)
        wz = float(wz_deg_s)
        twist.linear.x = (vx / 1000.0) if math.isfinite(vx) else 0.0
        twist.linear.y = (vy / 1000.0) if math.isfinite(vy) else 0.0
        twist.angular.z = math.radians(wz) if math.isfinite(wz) else 0.0
        self.cmd_pub.publish(twist)

    def _persist_chassis_arm_servo(self, *, sync_tray_load_pose: bool = False, sync_turntable_view: bool = False) -> None:
        cfg = self.chassis_arm_servo.status()["config"]
        payload: dict = {"chassis_arm_servo": cfg}
        if sync_tray_load_pose:
            doc = self._read_workcell_doc()
            tt = dict(doc.get("tray_turntable") or {})
            tt["load_pose"] = {
                "z": float(cfg["safe_z_mm"]),
                "x": float(cfg["tray_x_mm"]),
                "r": float(cfg["tray_r_deg"]),
            }
            payload["tray_turntable"] = tt
        if sync_turntable_view:
            payload["turntable_view"] = {
                "x": float(cfg["observe_x_mm"]),
                "r": float(cfg["observe_r_deg"]),
                "z": float(cfg["observe_z_mm"]),
            }
        self.save_workcell_poses(payload)

    def chassis_arm_servo_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        if action == "status":
            return {"ok": True, "chassis_arm_servo": self.chassis_arm_servo.status()}
        if action == "stop":
            st = self.chassis_arm_servo.stop("user_stop")
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_observe":
            st = self.chassis_arm_servo.teach_observe_pose(self._static_read_arm_state())
            self._persist_chassis_arm_servo(sync_turntable_view=True)
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_start_pose":
            st = self.chassis_arm_servo.teach_start_pose(self._static_read_arm_state())
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_tray":
            st = self.chassis_arm_servo.teach_tray_pose(self._static_read_arm_state())
            self._persist_chassis_arm_servo(sync_tray_load_pose=True)
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_grab_z":
            st = self.chassis_arm_servo.teach_grab_z(self._static_read_arm_state())
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_target_uv":
            color_raw = body.get("color", 0)
            cid = 0 if str(color_raw) == "0" else resolve_color_id(color_raw)
            with self._lock:
                mats = list(self.materials)
                rx_at = self.materials_received_at
            st = self.chassis_arm_servo.teach_target_uv(mats, rx_at, color_id=cid)
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_turntable_ref":
            tt, rx_at = self._servo_read_turntable()
            st = self.chassis_arm_servo.teach_turntable_ref(tt, rx_at)
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "config":
            overrides = {k: v for k, v in body.items() if k != "action"}
            st = self.chassis_arm_servo.configure(**overrides)
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "go_observe":
            self._ensure_tray_cal_exited()
            with self._arm_track_io_lock:
                self.arm_auto_home.abort("switched_to_go_observe")
            st = self.chassis_arm_servo.start_go_observe()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "preview_tray":
            self._ensure_tray_cal_exited()
            with self._arm_track_io_lock:
                self.arm_auto_home.abort("switched_to_preview_tray")
            slot_arg = body.get("tray_slot", body.get("slot"))
            slot_val = None if slot_arg is None else int(slot_arg)
            st = self.chassis_arm_servo.start_preview_tray(slot=slot_val)
            return {"ok": True, "chassis_arm_servo": st}
        if action == "start":
            self._ensure_tray_cal_exited()
            with self._arm_track_io_lock:
                self.arm_auto_home.abort("switched_to_chassis_arm_servo")
            mode = str(body.get("mode", "full_grab")).strip().lower()
            color_raw = body.get("color", 4)
            color_val = 0 if str(color_raw) == "0" else resolve_color_id(color_raw)
            slot_arg = body.get("tray_slot", body.get("slot"))
            slot_val = None if slot_arg is None else int(slot_arg)
            place_arg = body.get("place_in_tray")
            place_val = None if place_arg is None else bool(place_arg)
            count_arg = body.get("grab_count", body.get("count"))
            count_val = None if count_arg is None else int(count_arg)
            colors_val = body.get("colors")
            skip = {"action", "mode", "color", "tray_slot", "slot", "place_in_tray", "grab_count", "count", "colors"}
            overrides = {k: v for k, v in body.items() if k not in skip}
            st = self.chassis_arm_servo.start(
                mode=mode,
                color=color_val,
                tray_slot=slot_val,
                place_in_tray=place_val,
                grab_count=count_val,
                colors=colors_val,
                **overrides,
            )
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        raise ValueError(f"unsupported chassis_arm_servo action: {action!r}")

    def _read_servo_status(self) -> tuple[dict, dict]:
        with self._lock:
            return (
                dict(self.lower_status.get("gripper") or {}),
                dict(self.lower_status.get("gripper_cal") or {}),
            )

    def _ensure_tray_cal_exited(self) -> None:
        if self.tray_cal.is_active():
            try:
                self.tray_cal.exit(force=True)
            except Exception as exc:
                self._log(f"tray_cal auto-exit warning: {exc}")

    def tray_cal_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        if action == "status":
            return {"ok": True, "tray_cal": self.tray_cal.status()}
        if action == "configure_indexing":
            return {"ok": True, "tray_cal": self.tray_cal.configure_indexing(
                body.get("step_deg", 60), body.get("direction", 1))}
        if action == "capture_base":
            return {"ok": True, "tray_cal": self.tray_cal.capture_base()}
        if action == "enter":
            sid_raw = body.get("servo_id")
            sid = int(sid_raw) if sid_raw is not None else None
            return {"ok": True, "tray_cal": self.tray_cal.enter(servo_id=sid)}
        if action == "exit":
            return {"ok": True, "tray_cal": self.tray_cal.exit(force=True)}
        if action == "set_midpoint":
            return {"ok": True, "tray_cal": self.tray_cal.set_midpoint()}
        if action == "capture":
            return {"ok": True, "tray_cal": self.tray_cal.capture(int(body.get("slot", 0)))}
        if action == "clear":
            return {"ok": True, "tray_cal": self.tray_cal.clear()}
        raise ValueError(f"unsupported tray_cal action: {action!r}")

    def tray_command(self, body: dict) -> dict:
        action = str(body.get("action", "move")).strip().lower()
        doc = self._read_workcell_doc()
        tt = doc.get("tray_turntable") or {}
        servo_id = int(body.get("servo_id", tt.get("servo_id", 2)))
        speed = max(0, min(4095, int(body.get("speed", tt.get("speed", 500)))))
        slots = {str(k): int(v) for k, v in (tt.get("slot_positions") or {"0": 682, "1": 2048, "2": 3413}).items()}

        if action == "set_speed":
            tt["speed"] = speed
            self.save_workcell_poses({"tray_turntable": tt})
            self.tray_cal.sync_from_config(tt)
            self._log(f"tray servo speed saved: {speed}")
            return {"ok": True, "speed": speed, "tray_cal": self.tray_cal.status()}

        if action == "set_slot":
            slot = str(int(body.get("slot", 0)))
            pos = max(0, min(4095, int(body.get("pos", slots.get(slot, 2048)))))
            slots[slot] = pos
            tt["slot_positions"] = slots
            tt["captured_mask"] = (int(tt.get("captured_mask") or 0) | (1 << int(slot))) & 0x07
            self.save_workcell_poses({"tray_turntable": tt})
            self.tray_cal.sync_from_config(tt)
            return {"ok": True, "slot": int(slot), "pos": pos, "slot_positions": slots, "tray_cal": self.tray_cal.status()}

        # 托盘转动联锁：Z 轴必须到位（停在目标上、不在运动）才允许转托盘，
        # 否则臂还在升降过程中托盘就转，会撞到料/臂。
        lim2 = self._saved_arm_cal.get("2") or {}
        need_z = lim2.get("tray_rotate_requires_z")
        if need_z is None:
            need_z = True
        if need_z:
            zinfo = self._static_read_arm_state().get("0") or {}
            zpos = float(zinfo.get("pos") or 0.0)
            ztgt = float(zinfo.get("target") if zinfo.get("target") is not None else zpos)
            zstate = str(zinfo.get("state_name") or "")
            zmoving = bool(zinfo.get("moving"))
            if zstate != "READY" or zmoving or abs(zpos - ztgt) > 2.0:
                raise RuntimeError(
                    f"Z 轴未到位（pos={zpos:.1f} target={ztgt:.1f} state={zstate}），禁止转动托盘")

        self._ensure_tray_cal_exited()

        if body.get("pos") is not None:
            target = max(0, min(4095, int(body["pos"])))
            slot_val = None
        elif body.get("slot") is not None:
            if tt.get("calibration_mode") == "single_reference" and (
                    tt.get("base_tick") is None or int(tt.get("captured_mask", 0)) != 7):
                raise ValueError("请先手动对准槽位0并记录一次基准")
            slot_val = str(int(body["slot"]))
            if slot_val not in slots:
                raise ValueError(f"unknown tray slot: {slot_val}")
            target = max(0, min(4095, int(slots[slot_val])))
        else:
            raise ValueError("tray command requires 'slot' or 'pos'")

        res = self.arm_command({
            "op": 28,
            "axis": servo_id,
            "target_cmm": target,
            "speed": speed,
            "accel": 0,
        })
        if body.get("speed") is not None and int(tt.get("speed", 500)) != speed:
            tt["speed"] = speed
            self.save_workcell_poses({"tray_turntable": tt})
            self.tray_cal.sync_from_config(tt)
        self._log(f"tray servo id={servo_id} slot={slot_val} pos={target} spd={speed}")
        res["pos"] = target
        res["slot"] = None if slot_val is None else int(slot_val)
        res["servo_id"] = servo_id
        res["speed"] = speed
        return res

    def _stream_active(self) -> bool:
        return self._stream_proc_alive() or self._systemd_stream_active()

    def _stream_proc_alive(self) -> bool:
        proc = self.stream_proc
        return proc is not None and proc.poll() is None

    def _systemd_stream_active(self) -> bool:
        result = subprocess.run(
            ["systemctl", "is-active", "r1-stream.service"],
            capture_output=True,
            text=True,
            timeout=4.0,
        )
        return result.stdout.strip() == "active"

    @staticmethod
    def _stream_port_open(port: int = 8090) -> bool:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.4):
                return True
        except OSError:
            return False

    def _stop_owned_stream(self) -> None:
        proc = self.stream_proc
        self.stream_proc = None
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=6.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass

    def stream_status(self) -> dict:
        return {
            "ok": True,
            "active": self._stream_active(),
            "managed": self._stream_proc_alive(),
        }

    def stream_command(self, action: str) -> dict:
        if action not in ("start", "stop"):
            raise ValueError("unsupported stream action")
        with self._stream_lock:
            if action == "start":
                if self._stream_active():
                    return {
                        "ok": True,
                        "active": True,
                        "managed": self._stream_proc_alive(),
                    }
                if self._stream_port_open():
                    raise RuntimeError(
                        "port 8090 is occupied by another process; "
                        "stop it before starting the UI stream"
                    )
                log = open("/tmp/r1_stream_ui.log", "ab", buffering=0)
                try:
                    proc = subprocess.Popen(
                        [
                            "/home/youyeetoo/ros2_ws/bin/ros2_run.sh",
                            "r1_stream",
                            "stream_node",
                        ],
                        cwd="/home/youyeetoo/ros2_ws",
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                finally:
                    log.close()
                self.stream_proc = proc
                deadline = time.monotonic() + 6.0
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        break
                    if self._stream_port_open():
                        break
                    time.sleep(0.2)
                if proc.poll() is not None:
                    self.stream_proc = None
                    raise RuntimeError(
                        "stream node exited during startup; "
                        "see /tmp/r1_stream_ui.log"
                    )
                self._log("vision stream start: active")
                return {"ok": True, "active": True, "managed": True}
            if self._stream_proc_alive():
                self._stop_owned_stream()
                self._log("vision stream stop: inactive")
                return {"ok": True, "active": self._stream_active(), "managed": False}
            if self._systemd_stream_active():
                raise RuntimeError(
                    "r1-stream.service is running; stop it with "
                    "'sudo systemctl stop r1-stream.service' first"
                )
            return {"ok": True, "active": False, "managed": False}

    def ops_command(self, body: dict) -> dict:
        request = OpsCommand.Request()
        request.command = str(body.get("command", "")).strip()
        response = self._call_service(
            self.ops_client, request, timeout_s=4.0
        )
        if not response.success:
            raise RuntimeError(response.message)
        return {"ok": True, "message": response.message}

    def motor_command(self, body: dict) -> dict:
        request = MotorDebug.Request()
        request.action = str(body.get("action", ""))
        request.wheel = int(body.get("wheel", 0))
        request.rpm = int(body.get("rpm", 0))
        request.position_scale = float(body.get("scale", 1.0))
        response = self._call_service(
            self.motor_client, request, timeout_s=4.0
        )
        if not response.success:
            raise RuntimeError(response.message)
        return {"ok": True, "message": response.message}

    def service_reset(self) -> dict:
        response = self._call_service(
            self.reset_client, Trigger.Request(), timeout_s=5.0
        )
        if not response.success:
            raise RuntimeError(response.message)
        return {"ok": True, "message": response.message}

    def snapshot(self) -> dict:
        now = time.monotonic()
        tray_cal_status = self.tray_cal.status()
        with self._lock:
            mission = self.mission_status
            odom = self.odom
            odom_fresh = (
                odom is not None
                and now - self.odom_received_at <= self.odom_timeout_s
            )
            serial_open = (
                now - self.diagnostic_received_at <= HARDWARE_SIGNAL_MAX_AGE_S
                and self.diagnostic_values.get("serial_connected") == "True"
            )
            pose_valid = self.base_pose_valid and (
                now - self.base_pose_received_at <= HARDWARE_SIGNAL_MAX_AGE_S
            )
            execution_blocker = self._execution_blocker(now)
            state_name = mission.state if mission is not None else "IDLE"
            phase = PHASE_CODE.get(state_name, "idle")
            route_state = ROUTE_STATE_CODE.get(state_name, 0)
            if mission is not None and mission.error_code:
                phase = "error"
            pose_x_m = None
            pose_y_m = None
            ros_yaw_deg = None
            map_pose_valid = False
            if odom_fresh and pose_valid:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.map_frame, self.base_frame, Time()
                    )
                    pose_x_m = transform.transform.translation.x
                    pose_y_m = transform.transform.translation.y
                    ros_yaw_deg = math.degrees(
                        _quaternion_yaw(transform.transform)
                    )
                    map_pose_valid = state_name in {
                        "RUNNING", "WAITING_QR", "COMPLETED", "CANCELED"
                    } and mission.stage not in {"STARTING", "PLANNING"}
                except Exception:
                    # During startup the TF tree may not yet contain map.
                    # Fall back to local odometry until map->odom arrives.
                    pose_x_m = odom.pose.pose.position.x
                    pose_y_m = odom.pose.pose.position.y
                    ros_yaw_deg = math.degrees(
                        _quaternion_yaw(odom.pose.pose)
                    )
            display_yaw_deg = (
                math.degrees(
                    math.atan2(
                        math.sin(math.radians(ros_yaw_deg - 90.0)),
                        math.cos(math.radians(ros_yaw_deg - 90.0)),
                    )
                )
                if ros_yaw_deg is not None
                else None
            )
            status = {
                "state": route_state,
                "error": int(mission.error_code) if mission else 0,
                "flags": (
                    (0x1 if odom_fresh else 0)
                    | (0x2 if mission and mission.running else 0)
                    | (0x20 if odom_fresh else 0)
                    | (
                        0x10
                        if self.diagnostic_values.get("motor_ready")
                        == "True"
                        else 0
                    )
                ),
                "identifier": self.route_id,
                "index": int(mission.current_index) if mission else 0,
                "count": int(mission.total_checkpoints) if mission else 0,
                "x": (
                    round(pose_x_m * 1000.0, 1)
                    if pose_x_m is not None
                    else None
                ),
                "y": (
                    round(pose_y_m * 1000.0, 1)
                    if pose_y_m is not None
                    else None
                ),
                "yaw": (
                    round(display_yaw_deg, 2)
                    if display_yaw_deg is not None
                    else None
                ),
                "ros_yaw": (
                    round(ros_yaw_deg, 2)
                    if ros_yaw_deg is not None
                    else None
                ),
                "uptime": round(now, 1),
                "ops_ready": pose_valid,
                "pose_valid": pose_valid,
                "map_pose_valid": map_pose_valid,
                "motor_ready": self.diagnostic_values.get("motor_ready")
                == "True",
                "stopped": state_name == "CANCELED",
                "estop": self.diagnostic_values.get("emergency_stop") == "True",
            }
            task = self.task_message
            qr = {
                "task": task.text if task is not None else (
                    mission.task_code if mission is not None else ""
                ),
                "confirmed": bool(task.confirmed) if task else False,
                "latched": bool(task.latched) if task else False,
                "age_s": float(task.age_s) if task else -1.0,
                "scans": int(task.scans) if task else 0,
                "hits": int(task.hits) if task else 0,
                "decode_ms": float(task.decode_ms) if task else 0.0,
                "decoder": task.decoder if task else "",
            }
            message = mission.message if mission is not None else ""
            vision_age = (
                round(now - self.materials_received_at, 2)
                if self.materials_received_at is not None
                else None
            )
            return {
                "phase": phase,
                "error": message if phase == "error" else "",
                "zone": self.selected_zone or None,
                "route_id": self.route_id,
                "stage": mission.stage if mission is not None else "",
                "plan": self._plan_summary(),
                "execution_ready": not execution_blocker,
                "execution_blocker": execution_blocker,
                "mission_options": {
                    "startup_scan_enabled": (
                        self.mission_startup_scan_enabled
                    ),
                    "wait_for_task_code": self.mission_wait_for_task_code,
                },
                "status": status,
                "rpm": [],
                "debug": {
                    "chassis": dict(self.diagnostic_values),
                    **{
                        k: dict(v) if isinstance(v, dict) else v
                        for k, v in self.lower_status.items()
                    },
                    "arm_auto_home": self.arm_auto_home.status(),
                    "chassis_arm_servo": self.chassis_arm_servo.status(),
                    "tray_cal": tray_cal_status,
                    "gripper_cal_saved": dict(self._saved_gripper_cal),
                    "arm_cal_saved": {k: dict(v) for k, v in self._saved_arm_cal.items()},
                    "ops_lines": [],
                },
                "board": dict(self.board_state),
                "qr": qr,
                "vision": {
                    "mode": self.vision_mode,
                    "materials": [dict(item) for item in self.materials],
                    "age_s": vision_age,
                    "detected": bool(self.materials)
                    and vision_age is not None
                    and vision_age <= 1.0,
                    "turntable": dict(self.turntable_state) if self.turntable_state else None,
                    "turntable_age_s": (
                        round(now - self.turntable_received_at, 2)
                        if self.turntable_received_at is not None
                        else None
                    ),
                    "pickup": dict(self.pickup_state) if self.pickup_state else None,
                    "pickup_age_s": (
                        round(now - self.pickup_received_at, 2)
                        if self.pickup_received_at is not None
                        else None
                    ),
                    "rings": dict(self.rings_state) if self.rings_state else None,
                    "rings_age_s": (
                        round(now - self.rings_received_at, 2)
                        if self.rings_received_at is not None
                        else None
                    ),
                },
                "task_progress": dict(self.task_progress),
                "events": list(self.events[-60:]),
                "serial_port": "/dev/ttyS7 via r1_base",
                "serial_open": serial_open,
                "control_owner": "ROS2",
            }

    def board_action(self, feature: str, action: str, query: dict) -> dict:
        if not SAFE_KEY.fullmatch(feature) or not SAFE_KEY.fullmatch(action):
            raise RuntimeError("invalid board API name")
        url = f"{self.board_api}/{feature}/{action}"
        clean = {
            str(key): str(value)
            for key, value in query.items()
            if value is not None and SAFE_KEY.fullmatch(str(key))
        }
        if clean:
            url += "?" + urllib.parse.urlencode(clean)
        return _http_json(url, timeout=15.0)

    def board_preview(self, feature: str, query: str):
        if not SAFE_KEY.fullmatch(feature):
            raise RuntimeError("invalid preview API name")
        url = f"{self.board_api}/{feature}/preview"
        if query:
            url += "?" + query
        return _http_bytes(url, timeout=15.0)

    def _poll_upstreams(self) -> None:
        while not self._stop.wait(self.poll_interval_s):
            if self.board_api:
                try:
                    data = _http_json(self.board_api + "/state")
                    with self._lock:
                        self.board_state = data.get("data") or data
                except Exception:
                    pass
                try:
                    manifest = _http_json(
                        self.board_api + "/manifest", timeout=5.0
                    )
                    with self._lock:
                        self.board_manifest = manifest
                except Exception:
                    pass
                try:
                    actions = _http_json(
                        self.board_api + "/actions", timeout=5.0
                    )
                    with self._lock:
                        self.board_actions = actions
                except Exception:
                    pass

    def start_http(self) -> None:
        Handler.bridge = self
        self._httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        self._httpd.daemon_threads = True
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever,
            name="r1-ui-http",
            daemon=True,
        )
        self._poll_thread = threading.Thread(
            target=self._poll_upstreams,
            name="r1-ui-upstream",
            daemon=True,
        )
        self._http_thread.start()
        self._poll_thread.start()
        self._log(f"web UI listening on http://{self.host}:{self.port}")

    def stop_http(self) -> None:
        self._stop.set()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
        for thread in (self._http_thread, self._poll_thread):
            if thread is not None:
                thread.join(timeout=2.0)

    def destroy_node(self) -> bool:
        self._stop_owned_stream()
        self._ensure_tray_cal_exited()
        if self.mission_goal_handle is not None:
            self.cancel_mission()
        try:
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        return super().destroy_node()


class Handler(BaseHTTPRequestHandler):
    bridge: BridgeNode

    def log_message(self, fmt, *args):
        if "stream" not in str(args):
            super().log_message(fmt, *args)

    def _send_json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self._send_bytes(body, "application/json; charset=utf-8", status)

    def _send_bytes(self, body: bytes, content_type: str, status=200, extra=None):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def _body_json(self):
        size = int(self.headers.get("Content-Length") or 0)
        if size <= 0 or size > 1024 * 1024:
            return {}
        return json.loads(self.rfile.read(size).decode("utf-8"))

    def do_GET(self):
        url = urllib.parse.urlsplit(self.path)
        query = urllib.parse.parse_qs(url.query, keep_blank_values=True)
        flat = {key: values[-1] for key, values in query.items()}
        try:
            if url.path == "/api/state":
                self._send_json(self.bridge.snapshot())
                return
            if url.path == "/api/stream/status":
                self._send_json(self.bridge.stream_status())
                return
            if url.path == "/api/plan":
                self._send_json(
                    {"ok": True, "plan": self.bridge.plan_document()}
                )
                return
            if url.path == "/api/field":
                self._send_json(self.bridge.field_document)
                return
            if url.path == "/api/workcell/poses":
                self._send_json(self.bridge.get_workcell_poses())
                return
            if url.path == "/api/ring_calib/status":
                self._send_json({"ok": True, **self.bridge.ring_calib.status()})
                return
            if url.path in ("/api/board/manifest", "/api/board/actions"):
                with self.bridge._lock:
                    data = (
                        self.bridge.board_manifest
                        if url.path.endswith("manifest")
                        else self.bridge.board_actions
                    )
                self._send_json(data)
                return
            if url.path.startswith("/api/board/action/"):
                parts = url.path.strip("/").split("/")
                if len(parts) != 5:
                    raise RuntimeError("invalid board action path")
                self._send_json(
                    self.bridge.board_action(parts[3], parts[4], flat)
                )
                return
            if url.path.startswith("/api/board/preview/"):
                feature = url.path.rsplit("/", 1)[-1]
                raw, headers, status = self.bridge.board_preview(
                    feature, url.query
                )
                extra = {}
                if headers.get("X-Preview-Meta"):
                    extra["X-Preview-Meta"] = headers["X-Preview-Meta"]
                self._send_bytes(
                    raw,
                    headers.get("Content-Type", "image/jpeg"),
                    status,
                    extra,
                )
                return
            if url.path == "/api/vision/stream":
                self._proxy_stream(flat)
                return
            if url.path in (
                "/api/vision/state",
                "/api/vision/stats",
                "/api/vision/result",
            ):
                upstream_path = {
                    "/api/vision/state": "/vision/state",
                    "/api/vision/stats": "/stats",
                    "/api/vision/result": "/qr/result",
                }[url.path]
                self._send_json(
                    _http_json(self.bridge.stream_url + upstream_path)
                )
                return
            if url.path == "/api/tools/qr.png":
                code = flat.get("code", "156+123+516+231")
                ok, errors, _notes = qr_maker.validate(code)
                if not ok:
                    raise RuntimeError("; ".join(errors))
                px = max(256, min(2048, int(flat.get("px", "945"))))
                grid = qr_maker.encode(
                    code,
                    ec=flat.get("ec", "M"),
                    version=int(flat["version"]) if flat.get("version") else None,
                    mask=int(flat["mask"]) if flat.get("mask") else None,
                )
                self._send_bytes(qr_maker.qr_png(grid, px=px), "image/png")
                return
            if url.path == "/api/tools/qr.pdf":
                code = flat.get("code", "156+123+516+231")
                ok, errors, _notes = qr_maker.validate(code)
                if not ok:
                    raise RuntimeError("; ".join(errors))
                grid = qr_maker.encode(code, ec="M")
                self._send_bytes(
                    qr_maker.board_pdf(grid),
                    "application/pdf",
                    extra={
                        "Content-Disposition": (
                            'attachment; filename="competition-task.pdf"'
                        )
                    },
                )
                return
            if url.path == "/api/tools/qr/info":
                code = flat.get("code", "156+123+516+231")
                ok, errors, notes = qr_maker.validate(code)
                self._send_json(
                    {
                        "ok": ok,
                        "code": code,
                        "errors": errors,
                        "notes": notes,
                        "description": qr_maker.describe(code),
                        "info": qr_maker.encode_info(code) if ok else {},
                    }
                )
                return
            if url.path == "/api/health":
                self._send_json(
                    {"ok": True, "node": "r1_ui_bridge", "pid": __import__("os").getpid()}
                )
                return
            rel = "index.html" if url.path in ("", "/") else url.path.lstrip("/")
            file = (STATIC / rel).resolve()
            if STATIC.resolve() not in file.parents or not file.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            content_type = (
                mimetypes.guess_type(str(file))[0]
                or "application/octet-stream"
            )
            if content_type.startswith("text/"):
                content_type += "; charset=utf-8"
            self._send_bytes(file.read_bytes(), content_type)
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)

    def do_HEAD(self):
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_POST(self):
        url = urllib.parse.urlsplit(self.path)
        try:
            body = self._body_json()
            if url.path == "/api/screen/plan":
                plan = self.bridge.select_zone(int(body.get("zone", 0)))
                self._send_json({"ok": True, "plan": plan})
            elif url.path == "/api/screen/start":
                self._send_json(
                    {"ok": True, **self.bridge.start_mission(
                        zone=body.get("zone"), revision=body.get("revision")
                    )}
                )
            elif url.path == "/api/control/connect":
                state = self.bridge.snapshot()
                self._send_json(
                    {
                        "ok": True,
                        "opened": state["serial_open"],
                        "owner": "ROS2",
                    }
                )
            elif url.path == "/api/control/disconnect":
                self.bridge.stop(False)
                self._send_json({"ok": True})
            elif url.path == "/api/control/stop":
                self._send_json(self.bridge.stop(False))
            elif url.path == "/api/control/estop":
                self._send_json(self.bridge.stop(True))
            elif url.path == "/api/control/velocity":
                self._send_json(self.bridge.publish_velocity(body))
            elif url.path == "/api/control/arm":
                self._send_json(self.bridge.arm_command(body))
            elif url.path == "/api/control/rotate_limit":
                self._send_json(self.bridge.set_rotate_limit(body))
            elif url.path == "/api/control/arm_speed":
                self._send_json(self.bridge.set_arm_speed(body))
            elif url.path == "/api/control/arm_move_xzr":
                self._send_json(self.bridge.arm_move_xzr(body))
            elif url.path == "/api/control/arm_auto_home":
                self._send_json(self.bridge.arm_auto_home_command(body))
            elif url.path == "/api/control/gripper_cal":
                self._send_json(self.bridge.gripper_cal_command(body))
            elif url.path == "/api/control/chassis_arm_servo":
                self._send_json(self.bridge.chassis_arm_servo_command(body))
            elif url.path == "/api/control/tray":
                self._send_json(self.bridge.tray_command(body))
            elif url.path == "/api/control/tray_cal":
                self._send_json(self.bridge.tray_cal_command(body))
            elif url.path == "/api/vision/mode":
                self._send_json(self.bridge.set_vision_mode(body))
            elif url.path == "/api/workcell/poses":
                self._send_json(self.bridge.save_workcell_poses(body))
            elif url.path == "/api/ring_calib/quick":
                res = self.bridge.ring_calib.quick_calibrate(
                    spacing_mm=float(body.get("spacing_mm", 150.0)),
                    samples=int(body.get("samples", 5)),
                )
                self.bridge._log(
                    f"ring_calib quick: px/mm={res['px_per_mm']:.4f} "
                    f"yaw={res['yaw_deg']:.2f}deg reload={res['reloaded']}"
                )
                self._send_json(res)
            elif url.path == "/api/ring_calib/capture":
                spacing_raw = body.get("spacing_mm")
                res = self.bridge.ring_calib.capture_step(
                    str(body.get("step") or ""),
                    spacing_mm=(float(spacing_raw) if spacing_raw is not None else None),
                    samples=int(body.get("samples", 5)),
                    manual_disp=body.get("manual_disp"),
                )
                self.bridge._log(
                    f"ring_calib step={res['step']} ({res['source']}): "
                    f"disp={res['disp_mm_deg']} err={res['vision_err']}"
                )
                self._send_json(res)
            elif url.path == "/api/ring_calib/solve":
                res = self.bridge.ring_calib.solve_and_save()
                self.bridge._log(
                    f"ring_calib solve: rms_xy={res['metrics']['rms_xy_mm']:.3f}mm "
                    f"reload={res['reloaded']}"
                )
                self._send_json(res)
            elif url.path == "/api/ring_calib/verify":
                self._send_json(self.bridge.ring_calib.verify())
            elif url.path == "/api/ring_calib/reset":
                self._send_json(self.bridge.ring_calib.reset())
            elif url.path in ("/api/stream/start", "/api/stream/stop"):
                self._send_json(
                    self.bridge.stream_command(url.path.rsplit("/", 1)[-1])
                )
            elif url.path == "/api/control/task_progress":
                self._send_json(self.bridge.set_task_progress(body))
            elif url.path == "/api/control/gripper":
                spd = max(0, min(4095, int(body.get("speed", self.bridge._saved_gripper_cal.get("speed") or 0))))
                if body.get("speed") is not None and self.bridge._saved_gripper_cal.get("speed") != spd:
                    self.bridge._saved_gripper_cal["speed"] = spd
                    self.bridge._save_arm_calibration()
                self._send_json(
                    self.bridge.arm_command(
                        {
                            "op": 9,
                            "axis": 0,
                            "target_cmm": int(body.get("position", 0)),
                            "speed": spd,
                        }
                    )
                )
            elif url.path == "/api/control/ops":
                self._send_json(self.bridge.ops_command(body))
            elif url.path == "/api/control/motor":
                self._send_json(self.bridge.motor_command(body))
            elif url.path == "/api/control/service_reset":
                self._send_json(self.bridge.service_reset())
            elif url.path.startswith("/api/board/action/"):
                parts = url.path.strip("/").split("/")
                if len(parts) != 5:
                    raise RuntimeError("invalid board action path")
                self._send_json(
                    self.bridge.board_action(parts[3], parts[4], body)
                )
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)

    def _proxy_stream(self, query):
        camera = query.get("camera", "main")
        path = "/qr/stream" if camera == "qr" else "/stream"
        ov_raw = str(query.get("overlay", "1")).strip().lower()
        use_overlay = ov_raw not in ("0", "false", "no", "off")
        target = self.bridge.stream_url + path + ("?overlay=1" if use_overlay else "")
        try:
            upstream = urllib.request.urlopen(target, timeout=10)
        except Exception as exc:
            self.send_error(HTTPStatus.BAD_GATEWAY, str(exc))
            return
        try:
            self.send_response(200)
            self.send_header(
                "Content-Type",
                upstream.headers.get(
                    "Content-Type",
                    "multipart/x-mixed-replace; boundary=frame",
                ),
            )
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            while True:
                chunk = upstream.read(32768)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        finally:
            upstream.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BridgeNode()
    node.start_http()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_http()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
