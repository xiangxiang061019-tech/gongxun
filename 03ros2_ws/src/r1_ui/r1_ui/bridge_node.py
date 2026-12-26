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
from functools import partial
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as RosPath
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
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
    SegmentStatus,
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
from dataclasses import asdict
from r1_mission.servo_tray import checked_load, integer, parse_tray, slot_index, tick
from r1_mission.arm_executor import (
    ArmWorkcellExecutor, SlotPose, arm_motor_detail, checked_ring, load_workcell_poses, ring_height,
)
from r1_mission.below_grab import (
    BelowGrabConfig, DescentCheck, MaterialFrame, fresh_materials, prepare_below,
    preview_below, valid_material_report, wait_below,
)
from r1_mission.workcell_config import (
    ARM_CAL_FILE, DEFAULT_POSES_PATH as WORKCELL_POSES_FILE, NAMES,
    arm_positions, bounded_defaults, calibration,
    checked, checked_pose, chassis_quiet, merge, number, read_doc, try_bus, update_file,
    FACTORY, rotate_gate, wheels_still,
)

from r1_mission.hand_eye import (
    calibrate, calibrate_single_drop, calibrate_three_ring_drop, fine_reference,
    scan_rings, solve_from_scan_and_ring, validate_scan,
)
from r1_mission.workcell_geometry import (
    Z_KEYS, preview as ring_preview, resolved_doc, model_for, work_heights,
    calibration_warnings, station_docs, work_z_patch,
)
from r1_mission.speed_accuracy import controls as speed_controls, control_patch
from r1_mission.ring_assist import parking_advice
from . import qr_maker
from .arm_auto_home import ArmAutoHomer
from .chassis_arm_servo_grab import (
    ChassisArmServoRunner,
    COLOR_NAMES,
    _clamp,
    resolve_color_id,
)
from .ring_calib_session import MODES, RingCalibSession, normalize_vision_root, sample_static
from r1_mission.station_runtime import frame_time
from r1_mission.camera_ops_extrinsic import MODE as CAMERA_MODE, status as camera_status, active as camera_active
from .tray_cal import TrayCalController
from .station_controls import StationControls
from .ops_controls import OpsBusy, OpsControls
from r1_mission.station_calibration import CalibrationError, mapping_from, view_pose

PICK_ROUTES = ("/api/workcell/work_z", "/api/workcell/hand_eye", "/api/workcell/below_grab", "/api/workcell/ring_slot")
ALIGN_ROUTE = "/api/mission/align_only"
ALIGN_PARAMETERS = ("station_align_only", "enable_station_ops")
BELOW_TUNING = ("offset_x_mm", "offset_r_deg", "px_per_mm_u", "px_per_mm_v", "polar_l0_mm", "sign_x", "sign_r",
                "min_dv_px", "half_width_px", "max_radius_ratio",
                "still_px", "still_dwell_s", "wait_timeout_s", "enabled", "motion_confirm_px",
                "motion_speed_px_s", "stop_speed_px_s", "min_still_frames")
READY_LABELS = dict(rings="一层三环", stacking="二层码垛", turntable="转盘外圆",
                    tray_turntable="旋转托盘", below_grab="转盘抓料", ring_slots="1–3 号环")


def _pick_color(value):
    color = integer(value, "目标颜色", 6)
    if not color:
        raise ValueError("请选择目标颜色 1–6")
    return color


def _pick_ring_id(value):
    idx = integer(value, "环号", 3)
    if not idx:
        raise ValueError("请选择 1–3 号环")
    return idx


STATIC = Path(__file__).resolve().parent / "static"
if not (STATIC / "index.html").is_file():
    # colcon --merge-install places data_files under share/r1_ui.
    STATIC = Path(get_package_share_directory("r1_ui")) / "static"
SAFE_KEY = re.compile(r"^[A-Za-z0-9_]+$")

DEFAULT_ARM_SMOOTH = {
    "0": {"speed_mm_s": 100.0, "accel_mm_s2": 320.0},
    "1": {"speed_mm_s": 75.0, "accel_mm_s2": 160.0},
    "2": {"speed_mm_s": 75.0, "accel_mm_s2": 100.0, "max_limit": 360.0},
}

DEFAULT_WORKCELL_POSES = {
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
        "auto_height_from_radius": True,
        "camera_height_at_view_z_mm": 390.0,
        "focal_radius_k": 90900.0,
        "tof_enabled": False,
        "tof_offset_mm": 0.0,
        "tof_grip_depth_from_top_mm": 35.0,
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
    reported_gate = None
    if axis == 2 and len(raw) >= 36 and raw[33] == 29:
        gate_cmm = struct.unpack_from("<H", raw, 34)[0]
        if gate_cmm <= 22000:
            reported_gate = gate_cmm / 100.
    axis_name, unit = ARM_AXIS_META.get(axis, (f"AXIS{axis}", "mm"))
    return {
        "axis": axis,
        "axis_name": axis_name,
        "unit": unit,
        "state": state,
        "state_name": ARM_STATE_NAMES.get(state, f"STATE_{state}"),
        "fault": fault,
        "fault_name": ARM_FAULT_NAMES.get(fault, f"FAULT_{fault}"),
        **arm_motor_detail(raw),
        "flags": flags,
        "homed": bool(flags & 0x01),
        "moving": bool(flags & 0x02),
        "arrived": bool(flags & 0x04),
        "home_active": bool(flags & 0x08),
        "motor_ok": bool(flags & 0x10),
        "limit_sw": bool(flags & 0x80),
        "pos": round(pos_cmm / 100.0, 2),
        "target": round(target_cmm / 100.0, 2),
        "pos_tenths": pos_tenths,
        "speed": round(speed_0p1 / 10.0, 1),
        "accel": accel,
        "units_per_rev": round(mpr_cmm / 100.0, 2) if mpr_cmm else None,
        "max_limit": round(max_0p1 / 10.0, 1) if max_0p1 else None,
        "last_reject": last_reject,
        "last_reject_name": ARM_REJECT_NAMES.get(last_reject, f"REJECT_{last_reject}"),
        "rotate_min_z_mm": reported_gate,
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
        self.vision_mode = "idle"  # Match the overlay's initial_mode until the first mode response.
        self.materials: list[dict] = []
        self.materials_received_at: float | None = None
        self.materials_captured_at: float | None = None
        self._material_stamp_ns = 0
        self._previous_material_frame = None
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
        self._init_hand_push()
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
        self._pose_stop = threading.Event()
        self._pose_owner = None
        self._workcell_lock = threading.RLock()
        self._mission_rx = -math.inf
        self._arm_segment_token = None
        self._gate_epoch = 0
        self._gate_sent_epoch = -1
        self._gate_uptime = None
        self._gate_retry_at = 0.0
        self._boot_autohome_inhibit = os.environ.get("R1_QUIET_BOOT") == "1"
        self._arm_track_requests = {}
        self._load_arm_calibration()
        self._init_chassis_arm_servo()
        self._init_tray_cal()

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
            SegmentStatus, "/r1/base/segment_status", self._on_arm_segment, 10,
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
        self._options_lock = threading.RLock()
        self._mission_options = dict.fromkeys(ALIGN_PARAMETERS)
        self._get_options = self.create_client(
            GetParameters, "/r1_mission/get_parameters", callback_group=self.group)
        self._set_options = self.create_client(
            SetParameters, "/r1_mission/set_parameters", callback_group=self.group)
        self.create_timer(1., self._refresh_options, callback_group=self.group)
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
        from . import field_api
        field_api.connect(self)
        self.station_controls = StationControls(self, self._effective_doc)
        self.ops_controls = OpsControls(self)
        self.create_timer(.2, self.ops_controls.tick, callback_group=self.group)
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
            self._mission_rx = time.monotonic()
            if message.running and self._pose_owner is not None:
                self._pose_stop.set()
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
            if controls := getattr(self, "ops_controls", None):
                controls.odometry(message, self.odom_received_at)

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

    def _on_arm_segment(self, msg: SegmentStatus) -> None:
        with self._lock:
            if msg.state in (SegmentStatus.RECEIVING, SegmentStatus.READY, SegmentStatus.RUNNING):
                self._arm_segment_token = msg.token
                if self._pose_owner is not None:
                    self._pose_stop.set()
            elif msg.token == self._arm_segment_token and msg.state in (
                    SegmentStatus.DONE, SegmentStatus.STOPPED, SegmentStatus.ERROR):
                self._arm_segment_token = None

    def _track_gate_link(self, values, now):
        # Both the serial link and the board can restart without restarting the UI.
        try:
            uptime = int(values["lower_uptime_ms"])
            fresh = (values["serial_connected"] == "True" and uptime >= 0
                     and 0 <= float(values["status_age_s"]) < .25)
        except (KeyError, TypeError, ValueError):
            fresh = False
        if not fresh:
            self._gate_uptime = None
            return
        reboot = self._gate_uptime is not None and uptime < self._gate_uptime
        if reboot or self._gate_uptime is None or now - self.diagnostic_received_at > .60:
            self._gate_epoch += 1
            self._gate_retry_at = 0.
            if reboot:
                self._arm_segment_token = None
                if self._pose_owner is not None:
                    self._pose_stop.set()
        self._gate_uptime = uptime

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name != "r1_base":
                continue
            values = {
                item.key: item.value for item in status.values
            }
            with self._lock:
                now = time.monotonic()
                self._track_gate_link(values, now)
                if controls := getattr(self, "ops_controls", None):
                    controls.diagnostic(values, now)
                if self._pose_owner is not None and (
                        values.get("emergency_stop") == "True" or not wheels_still(values, 50)):
                    # Latch brief drive commands even between two arm service calls.
                    self._pose_stop.set()
                self.diagnostic_values = values
                self.diagnostic_received_at = now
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
            self._previous_material_frame = None
            if self._material_stamp_ns and self.materials_captured_at is not None:
                previous = self.materials_captured_at
                self._previous_material_frame = MaterialFrame(
                    (dict(m, captured=previous) for m in self.materials), previous, self._material_stamp_ns)
            valid = valid_material_report(message)
            self.materials = items if valid else []
            self.materials_received_at = received_at
            if stamp_ns > self._material_stamp_ns and age_s >= 0:
                self._material_stamp_ns = stamp_ns
                self.materials_captured_at = received_at - age_s if valid else None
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
            self._hand_table = dict(layer="turntable", stamp_ns=stamp_ns, captured=now-age_s,
                detected=data["detected"], stable=data["stable"], radius_px=float(message.radius_px),
                centres=((float(message.center_x_px), float(message.center_y_px)),))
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
            timing = frame_time(self, message)
            if timing["stamp_ns"] > getattr(self, "_hand_rings", {}).get("stamp_ns", 0):
                self._hand_rings = dict(**timing, detected=data["detected"], stable=data["stable"],
                    layer="stacking" if data["scope"].startswith("stacked") else "rings",
                    partial=data["scope"] == "partial",
                    centres=tuple((float(r.center_x), float(r.center_y)) for r in message.rings))
            self.rings_state = data
            self.rings_received_at = now

    def _rotate_gate(self):
        return rotate_gate((self._saved_arm_cal.get("2") or {}).get("rotate_min_z_mm"))

    def _gate_feedback(self, now):
        # Only the R payload has marker 29. Z uses these bytes for homing.
        with self._lock:
            r = (self.lower_status.get("arm") or {}).get("2") or {}
            if 0 <= now - r.get("rx_mono", -math.inf) <= .60:
                return r.get("rotate_min_z_mm")
        return None

    def _gate_command(self):
        return {"op": 29, "axis": 2, "target_cmm": round(self._rotate_gate() * 100)}

    def _restore_rotate_gate(self, now):
        # Calibration is independent of homing, OPS and automatic startup motion.
        with self._lock:
            epoch = self._gate_epoch
            if (self._gate_uptime is None or now - self.diagnostic_received_at > .60
                    or self._arm_segment_token is not None or now < self._gate_retry_at
                    or 2 in self._arm_track_requests):
                return
            if (self._gate_sent_epoch == epoch
                    and self._gate_feedback(now) in (None, self._rotate_gate())):
                return
            self._gate_retry_at = now + 1.
        if self._send_arm_track_request(self._gate_command(), now):
            self._gate_sent_epoch = epoch

    def _on_arm_track_tick(self) -> None:
        if getattr(self, "station_controls", None) is not None:
            self.station_controls.tick()
        if not self._arm_track_io_lock.acquire(blocking=False):
            return
        try:
            now = time.monotonic()
            if self._bench_active() or self.tray_cal.is_active():
                return
            if self._arm_track_requests:
                self._poll_arm_track_requests(now, {})
            if not self._mission_busy() and not self.chassis_arm_servo.is_active():
                self._restore_rotate_gate(now)
            if (self._mission_busy() or self._arm_segment_token is not None
                    or not self._servo_chassis_stopped()):
                if self.arm_auto_home.is_active():
                    self.arm_auto_home.abort("base_not_stationary")
                return
            if (self._gate_sent_epoch != self._gate_epoch
                    or self._arm_track_requests.get(2, (None,))[0] == 29
                    or self._gate_feedback(now) not in (None, self._rotate_gate())):
                return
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
        if (link_ok and not self._gripper_id_ensured and not self.tray_cal.is_active()
                and self._tray_lease is None and self._pose_owner is None):
            try:
                if self.arm_client.service_is_ready():
                    self.arm_client.call_async(
                        self._arm_request({"op": 10, "axis": 0, "target_cmm": 1, "speed": 0})
                    )
                    self._gripper_id_ensured = True
                    self._log("ensured STM32 servo polling ID=1 (gripper)")
            except Exception as exc:
                self._log(f"ensure gripper id warning: {exc}")
        home_cmds = self.arm_auto_home.step(
            arm_map,
            estop,
            link_ok,
            now,
            busy_axes=self._arm_track_requests,
            saved_z_max=saved_z_max,
            rotate_min_z_mm=self._rotate_gate(),
            external_busy=bool(servo_grab_active or self.tray_cal.is_active() or self._boot_autohome_inhibit),
        )
        for cmd in home_cmds:
            if cmd["op"] == 2:
                saved = self._saved_arm_cal[str(cmd["axis"])]
                cmd["speed"] = round(float(saved["speed_mm_s"]) * 10)
                cmd["accel"] = round(float(saved["accel_mm_s2"]))
            if not self._send_arm_track_request(cmd, now):
                if int(cmd["op"]) in (1, 2, 13):
                    self.arm_auto_home.abort("arm_service_unavailable")
                break
        if self.arm_auto_home.is_active() or home_cmds:
            return
        if self.arm_auto_home.state == "failed":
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
                if saved_max is not None and (live_max is None or abs(float(live_max) - float(saved_max)) > 0.05001):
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
                if op == 29:
                    self._gate_sent_epoch = -1
                    self._gate_retry_at = now + 1.
                if op in (1, 2, 13) and self.arm_auto_home.is_active():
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

    def _read_mission_options(self):
        with self._options_lock:
            req = GetParameters.Request(names=list(ALIGN_PARAMETERS))
            values = self._call_service(self._get_options, req, 1.).values
            if len(values) != len(ALIGN_PARAMETERS) or any(
                    v.type != ParameterType.PARAMETER_BOOL for v in values):
                raise RuntimeError("任务节点未提供纯纠偏参数")
            self._mission_options = {k: v.bool_value for k, v in zip(ALIGN_PARAMETERS, values)}
            return self._mission_options

    def _refresh_options(self):
        # Keep the high-frequency /api/state path independent of ROS service latency.
        if not self._options_lock.acquire(blocking=False):
            return
        try:
            if self._get_options.service_is_ready():
                self._read_mission_options()
            else:
                self._mission_options = dict.fromkeys(ALIGN_PARAMETERS)
        except Exception:
            self._mission_options = dict.fromkeys(ALIGN_PARAMETERS)
        finally:
            self._options_lock.release()

    def align_only_status(self):
        options = self._read_mission_options()
        return dict(ok=True, enabled=options["station_align_only"], **options)

    def set_align_only(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("enabled 必须是布尔值")
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("已有规划或启动请求正在处理")
        try:
            with self._options_lock:
                if self._mission_busy() or self._bench_active():
                    raise RuntimeError("任务或工位操作占用中")
                current = self._read_mission_options()
                if enabled and current["enable_station_ops"]:
                    raise RuntimeError("比赛档 stations-* 禁止启用纯纠偏开关")
                value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=enabled)
                req = SetParameters.Request(parameters=[Parameter(name="station_align_only", value=value)])
                if self._mission_busy() or self._bench_active():
                    raise RuntimeError("任务或工位操作占用中")
                results = self._call_service(self._set_options, req, 2.).results
                if len(results) != 1 or not results[0].successful:
                    raise RuntimeError(results[0].reason if results else "任务参数写入失败")
                status = self.align_only_status()
                if status["enabled"] != enabled:
                    raise RuntimeError("任务参数回读不一致，请刷新")
                return status
        finally:
            self._mission_command_lock.release()

    def start_mission(self, *, zone=None, revision=None) -> dict:
        if self._bench_active():
            raise RuntimeError("工位操作占用底盘")
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("已有规划或启动请求正在处理。")
        try:
            if (self.arm_auto_home.is_active() or self.chassis_arm_servo.is_active()
                    or self.tray_cal.is_active() or self._pose_owner is not None
                    or any(a.get("moving") for a in self._static_read_arm_state().values())):
                raise RuntimeError("请先停止机械臂调试并等待停稳")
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
        options = self._read_mission_options()
        if options["station_align_only"]:
            if options["enable_station_ops"]:
                raise RuntimeError("比赛档 stations-* 禁止启用纯纠偏开关")
            goal.wait_for_task_code = False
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
        if self._bench_active() or self._mission_busy():
            raise RuntimeError("任务期间不能点动底盘")
        if self._pose_owner is not None or self.tray_cal.is_active():
            raise RuntimeError("机械臂位姿切换或托盘对准期间禁止底盘点动")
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
        self._pose_stop.set()
        if controls := getattr(self, "ops_controls", None):
            controls.abort()
        if self._bench_active():
            self.station_controls.cancel()
            self.cmd_pub.publish(Twist())
        reason = "emergency_stop" if emergency else "stop"
        self.arm_auto_home.abort(reason)
        self.chassis_arm_servo.stop(reason)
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
        try:
            self._ensure_tray_cal_exited()
        except Exception as exc:
            self._log(f"托盘未能退出对准，请重试锁力: {exc}")
        self._log("emergency stop requested" if emergency else "stop requested")
        return {"ok": True, "mission_canceled": canceled}

    def arm_command(self, body: dict) -> dict:
        op = int(body.get("op", 0))
        if not 0 <= op <= 255:
            raise ValueError("操作码超出协议范围")
        if op in (15, 18):
            raise ValueError("请使用有停稳检查的 OPS 倍率与底盘重初始化接口")
        if op == 28 or (op == 10 and int(body.get("target_cmm", 0)) != 1):
            raise ValueError("请使用带 Z 联锁的托盘接口")
        if op != 3 and self.tray_cal.is_active():
            self._ensure_tray_cal_exited()
        if self._bench_active():
            if int(body.get("op", 0)) == 3:
                self.station_controls.cancel()
            else:
                raise RuntimeError("自动对准期间禁止手动操作机械臂")
        if int(body.get("op", 0)) == 29:
            if int(body.get("axis", -1)) != 2 or "target_cmm" not in body:
                raise ValueError("旋转高度需要 R 轴和明确的目标值")
            return self.set_rotate_limit({"min_z_mm": int(body["target_cmm"]) / 100})
        if int(body.get("op", 0)) in (1, 5, 12, 13) and not self._servo_chassis_stopped():
            raise RuntimeError("请先确认底盘停稳再回零或修改机械标定")
        if int(body.get("op", 0)) == 3 and self._pose_owner is not None:
            self._pose_stop.set()
            return self._send_arm_command(body)
        if self._pose_owner is not None:
            raise RuntimeError("位姿切换中")
        with self._arm_track_io_lock:
            op = int(body.get("op", 0))
            axis = int(body.get("axis", 0))
            if op == 1 and axis == 0:
                # Match the all-axis precondition for the standalone Z button.
                z = self._static_read_arm_state().get("0") or {}
                saved = (self._saved_arm_cal.get("0") or {}).get("max_limit")
                now = time.monotonic()
                if (self.arm_auto_home.is_active() or self.chassis_arm_servo.is_active()
                        or 0 in self._arm_track_requests or z.get("state_name") != "READY"
                        or not self.arm_auto_home._axis_healthy(z) or z.get("moving")
                        or now - float(z.get("rx_mono") or 0.) > .6):
                    raise RuntimeError("Z 轴未就绪，请先停止其他动作并确认反馈")
                if saved is not None and not max(1., self._rotate_gate()) <= float(saved) <= 500:
                    raise ValueError("请先校准 Z 行程上限")
                if not self.arm_auto_home._limit_matches(z, saved, self._rotate_gate()):
                    if saved is None:
                        raise RuntimeError("缺少 Z 行程上限")
                    self._send_arm_command({"op": 13, "axis": 0, "target_cmm": round(float(saved)*100)})
                    raise RuntimeError("已下发 Z 上限，确认回读后请重新点击单轴回零")
            if op == 8 and axis == 0:
                raise RuntimeError("Z 轴禁止碰撞自动测程，请在静止时输入实测可用行程上限。")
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
            if op == 13 and axis == 0:
                top = int(cmd_body["target_cmm"]) / 100.
                if not max(1., self._rotate_gate()) <= top <= 500.:
                    raise ValueError("Z 上限须在 1 到 500 mm 之间，且不得低于最低旋转高度")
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
        if not self._arm_track_io_lock.acquire(blocking=False):
            raise RuntimeError("机械臂操作中，暂不能写入旋转标定")
        try:
            if (self._pose_owner is not None or self._mission_busy()
                    or self.arm_auto_home.is_active() or self.chassis_arm_servo.is_active()
                    or self.tray_cal.is_active() or self._arm_segment_token is not None):
                raise RuntimeError("请先结束任务或机械臂动作")
            return self._write_rotate_limit(body)
        finally:
            self._arm_track_io_lock.release()

    def _write_rotate_limit(self, body: dict) -> dict:
        entry = dict(self._saved_arm_cal.get("2") or {})
        changed = {}
        if body.get("min_z_mm") is not None:
            live = self._static_read_arm_state().get("0") or {}
            top = (self._saved_arm_cal.get("0") or {}).get("max_limit")
            if top is None:
                top = live.get("max_limit")
            value = rotate_gate(body["min_z_mm"], FACTORY["z"][1] if top is None else top)
            entry["rotate_min_z_mm"] = changed["rotate_min_z_mm"] = value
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
            # Merge only the edited fields. An I/O error must not report success.
            with self._workcell_lock:
                update_file(ARM_CAL_FILE, {"arm_limits": {"2": changed}})
                self._saved_arm_cal["2"] = entry
            if "rotate_min_z_mm" in changed:
                epoch = self._gate_epoch
                self._gate_sent_epoch = -1
                try:
                    self._send_arm_command(self._gate_command())
                except Exception as exc:
                    self._gate_retry_at = time.monotonic() + 1.
                    raise RuntimeError(f"高度已保存，下位机发送失败，将自动重试。{exc}") from exc
                self._gate_sent_epoch = epoch
                self._gate_retry_at = time.monotonic() + 1.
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
            "rotate_min_z_mm": self._rotate_gate(),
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
        """Move selected axes, waiting for the calibrated height before rotating."""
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
            _zgate = self._rotate_gate()
            if "r" in targets and targets.get("z", cur_z) < _zgate:
                raise RuntimeError(f"R 轴旋转要求 Z ≥ {_zgate:g} mm，请先抬升或同时设置 Z 目标")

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
                if cur_z < _zgate:
                    deadline = time.monotonic() + 4.0
                    while time.monotonic() < deadline:
                        if self._static_is_estop():
                            raise RuntimeError("emergency_stop")
                        z_live = float((self._static_read_arm_state().get("0") or {}).get("pos") or 0.0)
                        if z_live >= _zgate:
                            break
                        time.sleep(0.04)
                    else:
                        raise RuntimeError("等待 Z 达到最低旋转高度超时")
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
        z_gate = self._rotate_gate()
        z_now = float((self._static_read_arm_state().get("0") or {}).get("pos") or 0.0)
        if z_now < z_gate:
            raise RuntimeError(
                f"R 轴旋转需要 Z≥{z_gate:g} mm（当前 Z={z_now:.2f} mm），请先抬升")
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
        if int(body.get("op", 0)) == 28:
            raise ValueError("转槽只能经统一托盘执行器")
        if int(body.get("op", 0)) != 3:
            if self._mission_busy():
                raise RuntimeError("比赛任务占用底盘总线，禁止手动机械臂指令")
            if self._pose_owner not in (None, threading.get_ident()):
                raise RuntimeError("位姿切换中")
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
                    for key in ("min_limit", "rotate_min_z_mm"):
                        if item.get(key) is not None and math.isfinite(float(item[key])):
                            parsed[key] = float(item[key])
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
            update_file(ARM_CAL_FILE, payload)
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

    def _home_status(self):
        status = self.arm_auto_home.status()
        if self._boot_autohome_inhibit:
            status["enabled"] = False
            if status["state"] == "idle":
                status["reason"] = "本次服务启动保持静止。可手动回零，或现场确认后启用自动回零。"
        return status

    def arm_auto_home_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        overrides = {
            k: v for k, v in body.items()
            if k not in ("action", "force_all")
        }
        if action == "start":
            if self._mission_busy() or not self._servo_chassis_stopped() or self._pose_owner is not None:
                raise RuntimeError("请先确认任务空闲、底盘停稳")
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
                if "enabled" in overrides:
                    self._boot_autohome_inhibit = False
                self._save_arm_calibration()
            return {"ok": True, "arm_auto_home": st}
        if action == "status":
            return {"ok": True, "arm_auto_home": self._home_status()}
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
                self.materials_captured_at = None
                self._previous_material_frame = None
                self.turntable_state = None
                self.pickup_state = None
                self.rings_state = None
        self._log(f"vision mode -> {response.active_mode}")
        return {
            "ok": True,
            "mode": str(response.active_mode),
            "message": str(response.message),
        }

    def _mission_busy(self):
        with self._lock:
            return (self.mission_goal_handle is not None or self.mission_status is None
                    or getattr(self.mission_status, "stage", "") == "SYNC_OPS"
                    or self.mission_status.running or time.monotonic() - self._mission_rx > 1.5)

    def _pose_limits(self):
        return calibration(ARM_CAL_FILE, self._static_read_arm_state())

    def _effective_doc(self):
        return resolved_doc(WORKCELL_POSES_FILE, read_doc(WORKCELL_POSES_FILE), self._pose_limits())

    def _read_workcell_doc(self):
        limits = self._pose_limits()
        top = limits["z"]["max_limit"]
        defaults = merge(DEFAULT_WORKCELL_POSES, bounded_defaults(limits))
        defaults["height_model"] = dict(defaults["height_model"], safe_z_mm=top)
        raw = resolved_doc(WORKCELL_POSES_FILE, read_doc(WORKCELL_POSES_FILE), limits, display_only=True)
        doc = merge(defaults, raw)
        doc["tray_turntable"] = self._tray_view(raw, limits)
        return doc

    def _selected_slot(self):
        return getattr(getattr(self.chassis_arm_servo, "config", None), "tray_slot", 0)

    def _tray_view(self, raw, limits):
        try:
            tray = parse_tray(raw.get("tray_turntable", {}), limits)
            doc = tray.document()
            if tray.load_pose.saved:
                try:
                    tray.require(limits, ())
                except ValueError as exc:
                    doc["load_error"] = str(exc)
        except (TypeError, ValueError, AttributeError) as exc:
            doc = dict(enabled=False, captured_mask=0, error=str(exc))
        return dict(doc, selected_tray_slot=self._selected_slot())

    def get_workcell_poses(self):
        with self._workcell_lock:
            raw = read_doc(WORKCELL_POSES_FILE)
            doc = self._read_workcell_doc()
            saved = [n for n in NAMES if isinstance(raw.get(n), dict)
                     and all(k in raw[n] for k in ("zxr" if n == "qr_view" else "xr"))]
            warnings = calibration_warnings(doc, station_docs(WORKCELL_POSES_FILE))
            limits = self._pose_limits()
            for key in NAMES:
                try:
                    checked_pose(key, doc[key], limits)
                except ValueError as exc:
                    warnings[key] = f"{key} · {exc}，请修正并保存后再前往"
            return dict(ok=True, path=str(WORKCELL_POSES_FILE), poses=doc, warnings=warnings,
                        tray_turntable=doc["tray_turntable"], selected_tray_slot=self._selected_slot(),
                        saved=saved, limits=limits, rotate_min_z_mm=self._rotate_gate())

    def save_workcell_poses(self, body):
        src = body.get("poses", body)
        manual = (isinstance(src, dict) and any(k in src for k in NAMES)
                  and self._pose_owner != threading.get_ident())
        if manual and not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("启动、示教或前往请求正在处理")
        try:
            with self._workcell_lock:
                if manual and self._mission_busy():
                    raise RuntimeError("比赛执行中或任务状态已过期")
                return self._save_workcell_patch(body)
        finally:
            if manual:
                self._mission_command_lock.release()

    def _save_workcell_patch(self, body):
        src = body.get("poses", body)
        if not isinstance(src, dict):
            raise ValueError("位姿数据格式错误")
        if "tray_turntable" in src and not any(k in src for k in NAMES):
            raise ValueError("请从托盘专用卡片修改装料位与槽位")
        supported = (*NAMES, "height_model", "turntable_slots",
                     "tray_slots", "ring_slots", "look_and_move", "static_pick_tray", "chassis_arm_servo")
        patch = {k: v for k, v in src.items() if k in supported and isinstance(v, dict)}
        if not patch or any(name in src and name not in patch for name in NAMES):
            raise ValueError("缺少有效的位姿字段")
        limits = self._pose_limits()
        raw = read_doc(WORKCELL_POSES_FILE)
        for name in NAMES:
            if name in patch:
                data = merge(raw.get(name) or {}, patch[name])
                # Teaching stack Z on a legacy document must not require
                # re-teaching or pinning the inherited ground height.
                inherited = name == "place_view" and "z" not in patch[name] and data.get("z") is None
                if inherited:
                    effective = resolved_doc(WORKCELL_POSES_FILE, merge(raw, {name: data}), limits)
                    data["z"] = effective[name]["z"]
                patch[name] = checked_pose(name, data, limits)
                if inherited:
                    patch[name].pop("z")
                if name == "place_view" and "stack_z" not in data:
                    patch[name].pop("stack_z")
        if "turntable_view" in patch:
            if self.chassis_arm_servo.is_active():
                raise RuntimeError("请先停止转盘抓取")
            pose = patch["turntable_view"]
            observe = dict(observe_z_mm=pose["z"], observe_x_mm=pose["x"], observe_r_deg=pose["r"])
            patch["chassis_arm_servo"] = merge(patch.get("chassis_arm_servo", {}), observe)
        update_file(WORKCELL_POSES_FILE, patch)
        if "turntable_view" in patch:
            self.chassis_arm_servo.configure(**observe)
        self._log("saved workcell_poses.json")
        return self.get_workcell_poses()

    def _bench_active(self):
        return bool(getattr(getattr(self, "station_controls", None), "active", False))

    def _init_hand_push(self):
        self._hand_rings, self._hand_table = {}, {}
        self._hand_sessions = {
            layer: RingCalibSession(normalize_vision_root(self.board_api), layer=layer,
                pose_provider=self._hand_odom,
                view_provider=lambda k=layer: self._manual_ring_view(k),
                sampler=lambda url, k=layer, **kw: self._hand_sample(k),
                reloader=lambda url, k=layer: self._hand_mode(k))
            for layer in MODES}
        self.ring_calib = self._hand_sessions["rings"]

    def _hand_odom(self):
        with self._lock:
            age = time.monotonic()-self.odom_received_at if self.odom is not None else math.inf
            if not 0. <= age <= .20:
                return None
            if (not self.base_pose_valid or
                    time.monotonic()-self.base_pose_received_at > HARDWARE_SIGNAL_MAX_AGE_S):
                return None
        return self._current_odom_pose()

    def _hand_session(self, layer):
        if not isinstance(layer, str) or layer not in MODES:
            raise ValueError("未知手推标定图层")
        return self._hand_sessions[layer]

    def _manual_ring_view(self, layer="rings"):
        if reason := self._pose_motion_blocker():
            raise RuntimeError(reason)
        if (self._bench_active() or self.arm_auto_home.is_active() or self.tray_cal.is_active()
                or self.chassis_arm_servo.is_active() or self._arm_track_requests):
            raise RuntimeError("请先停止自动工位、回零、抓取或托盘校准")
        # No arm or chassis command is permitted here. With no odometry we
        # still require independent fresh four-wheel feedback and zero targets.
        with self._lock:
            now = time.monotonic()
            diag = self.diagnostic_values
            if (not 0. <= now-self.diagnostic_received_at <= .60
                    or diag.get("emergency_stop") != "False" or int(diag.get("actual_valid_mask", 0)) != 15
                    or not 0. <= float(diag.get("status_age_s", 1.)) < .25
                    or "wheel_rpm" not in diag or not wheels_still(diag, 30)):
                raise RuntimeError("请确认停稳并检查四轮反馈与急停")
            live_odom = self.odom is not None and now-self.odom_received_at <= .20
        if live_odom and not self._servo_chassis_stopped():
            raise RuntimeError("请先等待 OPS 停稳")
        saved = read_doc(WORKCELL_POSES_FILE)
        taught = view_pose(saved, layer)
        axes = self._static_read_arm_state()
        actual = arm_positions(axes, time.monotonic())
        for i, (k, tol) in enumerate((("z", .8), ("x", .8), ("r", .45))):
            target = float(axes[str(i)].get("target", math.nan))
            if (abs(actual[k]-taught[k]) > tol or not math.isfinite(target)
                    or abs(target-round(taught[k]*100)/100.) > 1e-7):
                raise RuntimeError(f"请先到对应观测位，{k.upper()} 轴未锁定")
        return taught

    def _hand_mode(self, layer):
        mode = MODES[layer]
        res = self.set_vision_mode(dict(mode=mode, reset_history=True))
        if res.get("mode") != mode:
            raise RuntimeError(f"视觉模式未切换到 {mode}")
        return True, mode

    def _hand_sample(self, layer):
        self._hand_mode(layer)
        def read():
            with self._lock:
                if self.vision_mode != MODES[layer]:
                    raise RuntimeError("采样时视觉模式改变")
                return self._hand_table if layer == "turntable" else self._hand_rings
        return sample_static(layer, read, lambda: self._manual_ring_view(layer))

    def hand_push(self, action, body):
        layer = body.get("layer", "rings")
        session = self._hand_session(layer)
        if action == "reset":
            return session.reset()
        if action not in ("view", "capture", "solve", "verify", "quick"):
            raise ValueError("未知手推操作")

        def run():
            if action == "view":
                saved = read_doc(WORKCELL_POSES_FILE)
                view_pose(saved, layer)
                # Arm motion always goes through the original entry gate,
                # including fresh OPS, rotation height and bus interlocks.
                self._execute_pose("legacy_view", "turntable_view" if layer == "turntable" else "place_view",
                                   layer == "stacking")
                self._manual_ring_view(layer)
                self._hand_mode(layer)
                return dict(ok=True, mode=MODES[layer], status=session.status())
            self._manual_ring_view(layer)
            if action == "capture":
                return session.capture_step(body.get("step"), spacing_mm=body.get("spacing_mm"),
                    samples=5, manual_disp=body.get("manual_disp"), fallback_disp=body.get("fallback_disp"))
            if action == "verify":
                return session.verify()
            if action == "quick":
                result = session.quick_calibrate(spacing_mm=body.get("spacing_mm", 150.), samples=5)
            else:
                result = session.solve_and_save()
            controls = self.station_controls
            with controls.lock:
                profile = controls.status()["profiles"][layer]
                if profile["ready"] and not controls.active:
                    # Record the completed offline solve as the latest job.
                    # No station request, heartbeat or base command is sent.
                    controls.stage = {"rings": "ROUGH_1", "stacking": "STORAGE_2",
                                      "turntable": "RAW_PICK_1"}[layer]
                    controls.action, controls.kind, controls.error = "hand_push", "done", ""
                    controls.events = [dict(type="reference", message="手推标定已保存")]
                result["stations"] = controls.status()
            result["status"]["calibrated"] = profile["ready"]
            self._log(f"hand_push {layer} {action} ready={profile['ready']} reload={result['reloaded']}")
            return result

        return self._pose_job(run)

    def _pose_motion_blocker(self):
        if self._pose_stop.is_set() or self._static_is_estop():
            return "已请求停止"
        if self._mission_busy():
            return "比赛任务占用底盘"
        with self._lock:
            if self._arm_segment_token is not None:
                return "F429 底盘运动段尚未释放"
            if not wheels_still(self.diagnostic_values, 50):
                return "底盘有轮速指令、实测轮速超限或轮速反馈缺失"
        return False

    def _pose_start_blocker(self, *, visual=False, calibrating=False):
        if reason := self._pose_motion_blocker():
            return reason
        if not self._servo_chassis_stopped():
            return "请确认四轮和 OPS 均已停稳"
        if (self.arm_auto_home.is_active() or self._bench_active()
                or (not visual and self.chassis_arm_servo.is_active())
                or (not calibrating and self.tray_cal.is_active()) or self._arm_track_requests):
            return "请先停止回零、抓取或校准"
        return False

    def _pose_send(self, op, axis, target, speed, accel, *, linked=False):
        if op != 3 and (reason := self._pose_motion_blocker()):
            return False, reason
        if op == 28:
            if axis != 2 or self.tray_cal.is_active() or self._read_servo_status()[1].get("active"):
                return False, "托盘 ID 无效或未退出对准"
            self._guard_tray(linked=linked)
        # The shared executor has validated the fresh calibration. Never use
        # a cached, older R clamp to change an already checked pose.
        response = self._call_service(self.arm_client, self._arm_request(dict(
            op=op, axis=axis, target_cmm=target, speed=speed, accel=accel)), timeout_s=4.0)
        return bool(response.success), str(response.message)

    def _pick_materials(self):
        # The receipt time cannot make an old exposure eligible.
        with self._lock:
            captured = self.materials_captured_at
            return MaterialFrame((dict(m, captured=captured) for m in self.materials),
                                 captured, getattr(self, "_material_stamp_ns", 0) or None,
                                 previous=getattr(self, "_previous_material_frame", None))

    def _pick_mapping(self, doc, layer):
        mapping = self.station_controls.store.load(layer, view_pose(doc, layer))
        if layer == "turntable" and mapping.radius <= 20.:
            raise ValueError("转盘外圆缺少有效基准半径")
        return mapping

    def _at_turntable_view(self, poses):
        current = arm_positions(self._static_read_arm_state(), time.monotonic())
        return all(abs(current[k] - getattr(poses.turntable_view, k)) <= tol
                   for k, tol in (("z", .8), ("x", .8), ("r", .45)))

    def _live_pick_circle(self, poses):
        try:
            if not self._at_turntable_view(poses):
                return None
            with self._lock:
                obs = getattr(self, "turntable_state", None) or {}
                captured = getattr(self, "turntable_received_at", None)
                if (obs.get("detected") is not True or captured is None
                        or not 0 <= time.monotonic() - captured < .6):
                    return None
                circle = tuple(number(obs.get(k), k) for k in ("center_x_px", "center_y_px", "radius_px"))
                return circle if circle[2] > 20. else None
        except (RuntimeError, ValueError, TypeError, OverflowError):
            return None

    def camera_ops_command(self, body):
        action = body.get("action", "calibrate")
        if action == "calibrate":
            if any(key not in ("action", "stage", "confirmed") for key in body):
                raise ValueError("外参只接受四姿态实测，禁止上传外参数值")
            return self.station_controls.start(dict(body, action="extrinsic"))
        mode = body.get("mode")
        if (action != "mode" or mode not in ("direct", "legacy") or
                set(body) != {"action", "mode", "confirmed"} or body.get("confirmed") is not True):
            raise ValueError("请确认切换看图直抓或旧版精对准")
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("任务或工位操作中")
        try:
            with self._workcell_lock:
                if self._mission_busy() or self._bench_active() or self._pose_owner is not None:
                    raise RuntimeError("比赛、工位或机械臂操作中")
                lease = try_bus()
                if lease is None:
                    raise RuntimeError("总线已被占用，无法切换三环模式")
                with lease:
                    before = read_doc(WORKCELL_POSES_FILE)
                    if mode == "direct":
                        camera_active({**before, CAMERA_MODE:mode})
                    doc = update_file(WORKCELL_POSES_FILE, {CAMERA_MODE:mode}, expected=before)
                    return dict(ok=True, camera_ops=camera_status(doc))
        finally:
            self._mission_command_lock.release()

    def workcell_readiness(self, color=1):
        color = _pick_color(color)
        with self._workcell_lock:
            doc = self._effective_doc()
            poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE,
                                        live=self._static_read_arm_state())
            scan = poses.hand_eye_scan or None
        ready = dict.fromkeys(READY_LABELS, False)
        errors = {}
        if scan:
            try:
                validate_scan(scan, poses)
            except (TypeError, ValueError) as exc:
                errors["hand_eye_scan"] = str(exc)
                scan = None
        circle = self._live_pick_circle(poses)
        source = "live" if circle else None
        camera = camera_status(poses)
        for layer in ("rings", "stacking", "turntable"):
            if layer != "turntable" and camera["mode"] != "legacy" and (camera["enabled"] or camera["error"]):
                reason = camera["error"] or (camera["stack_error"] if layer == "stacking" else "")
                if reason:
                    errors[layer] = reason
                else:
                    ready[layer] = True
                continue
            try:
                mapping = self._pick_mapping(doc, layer)
                if layer == "turntable" and circle is None:
                    circle = (*mapping.ref, mapping.radius)
                    source = "station"
                ready[layer] = True
            except (KeyError, ValueError, TypeError, OSError) as exc:
                errors[layer] = str(exc)
        try:
            poses.tray_turntable.require(poses.limits)
            ready["tray_turntable"] = True
        except ValueError as exc:
            errors["tray_turntable"] = str(exc)
        cfg = poses.below_grab
        try:
            prepare_below(poses)
            ready["below_grab"] = True
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            errors["below_grab"] = str(exc)
        rings = {}
        for idx, row in poses.ring_slots.items():
            values = dict(asdict(row), stack_z=ring_height(row, True),
                          saved=poses.ring_slots_saved[idx], stack_z_saved=poses.ring_stack_z_saved[idx])
            try:
                for stacked in (False, True):
                    checked_ring(row, poses.limits, stacked=stacked)
            except ValueError as exc:
                values["error"] = str(exc)
            rings[str(idx)] = values
        ready["ring_slots"] = all(r["saved"] and "error" not in r for r in rings.values())
        eye_ok = False
        try:
            model_for(poses)
            eye_ok = True
        except (ValueError, TypeError) as exc:
            errors["hand_eye"] = str(exc)
        layout = getattr(self, "layout", None)
        observed = {stacked:self._ring_pixels(poses, stacked) for stacked in (False, True)}
        solutions = {str(1+int(stacked)): ring_preview(
            poses, stacked, observed[stacked], layout=layout) for stacked in (False, True)}
        try:
            parking = parking_advice(poses, observed[False], layout) if eye_ok else {}
        except (ValueError, RuntimeError, TypeError, KeyError, OSError) as exc:
            parking = {}
            errors["parking"] = str(exc)
        warnings = calibration_warnings(poses, poses.visual_docs)
        errors.update(warnings)
        for layer in ("rings", "stacking", "turntable"):
            if layer in warnings:
                ready[layer] = False
        if eye_ok:
            ready["ring_slots"] = all("error" not in entry and entry["z"] is not None
                                      for layer in solutions.values() for entry in layer.values())
            for layer_id, records in solutions.items():
                for key, hit in records.items():
                    if "error" in hit:
                        errors.setdefault("ring_slots", f"{layer_id} 层 {key} 号环 · {hit['error']}")
            # A fresh image or a scan can differ from the fixed station used
            # by competition preflight. Check the stationary references too.
            if ready["ring_slots"] and ready["rings"] and ready["stacking"]:
                for stacked in (False, True):
                    plans = ring_preview(poses, stacked, layout=layout)
                    for key, hit in plans.items():
                        if "error" in hit:
                            ready["ring_slots"] = False
                            errors.setdefault("ring_slots", f"工位基准 {key} 号环 · {hit['error']}")
        lamps = {k: ready[k] for k in ("rings", "stacking", "turntable")}
        lamps["hand_eye"] = eye_ok
        lamps["four_z"] = len(poses.work_z) == 4 and ready["tray_turntable"]
        missing = [label for key, label in READY_LABELS.items() if not ready[key]]
        if not eye_ok:
            missing.append("自动手眼")
        if not lamps["four_z"]:
            missing.append("4个工作 Z")
        preview = preview_below(poses, circle, self._pick_materials(), color, time.monotonic())
        preview["circle_source"] = source
        message = "还差" + "、".join(missing) if missing else "已就绪，可切 stations-75 分档试验，默认 stations-95"
        if warnings or errors.get("ring_slots"):
            message = "。".join([message, *warnings.values(), *([errors["ring_slots"]] if errors.get("ring_slots") else [])])
        return dict(ok=True, ready=not missing, checks=ready, errors=errors, color=color, camera_ops=camera,
                    rings_ready=bool(eye_ok and len(poses.work_z)==4 and ready["rings"] and
                                     ready["stacking"] and ready["ring_slots"]),
                    warnings=warnings, z_limits=poses.limits["z"],
                    lamps=lamps, work_z=poses.work_z, auto_safe_z=poses.auto_safe_z,
                    hand_eye=poses.hand_eye, hand_eye_scan=scan, solutions=solutions, progress=getattr(self, "_eye_step", ""),
                    speed_accuracy=speed_controls(doc), parking=parking,
                    three_ring_drop=(poses.hand_eye_reference or {}).get("three_ring_drop") if eye_ok else None,
                    message=message,
                    below_grab=asdict(cfg), ring_slots=rings, ring_slots_saved=poses.ring_slots_saved,
                    below_wait=getattr(self, "_below_wait", ""),
                    preview=preview, active=self._pose_owner is not None)

    def workcell_pick_command(self, kind, body):
        generation = getattr(self, "_pick_generation", None)
        action = body.get("action")
        if action == "stop":
            # No waiting on the HTTP gate, arm I/O lock, bus or mission mutex.
            self._pick_generation = object()
            self._pose_stop.set()
            if self._pose_owner is not None:
                self._static_stop_arm_axes()
            return dict(ok=True, stopped=True)
        if kind == "work_z":
            if action not in ("save", "save_z") or type(body.get("z")) not in (int, float):
                raise ValueError("请填写有效的工作 Z 数值")
            if not self._mission_command_lock.acquire(blocking=False):
                raise RuntimeError("启动、示教或前往请求正在处理")
            try:
                with self._workcell_lock:
                    key = body.get("key")
                    patch = work_z_patch(read_doc(WORKCELL_POSES_FILE), self._pose_limits(), key, body["z"])
                    if self._mission_busy():
                        raise RuntimeError("比赛执行中或任务状态已过期")
                    update_file(WORKCELL_POSES_FILE, patch)
                    return dict(ok=True, key=key, z=patch[key], auto_safe_z=patch["auto_safe_z"])
            finally:
                self._mission_command_lock.release()
        if kind not in ("below_grab", "ring_slot", "hand_eye"):
            raise ValueError("未知示教类型")
        if self._mission_busy():
            raise RuntimeError("比赛执行中或任务状态已过期")

        if (kind, action) == ("ring_slot", "outer_view"):
            if not self._mission_command_lock.acquire(blocking=False):
                raise RuntimeError("启动、示教或前往请求正在处理")
            try:
                with self._workcell_lock:
                    if self._mission_busy() or self._pose_owner is not None:
                        raise RuntimeError("比赛或示教执行中")
                    poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE,
                                                live=self._static_read_arm_state())
                    if not camera_status(poses).get("outer_for_stack"):
                        raise ValueError("仅直接模式且两层同观测位可使用外圈")
                return self.set_vision_mode(dict(mode="ring_station", reset_history=True))
            finally:
                self._mission_command_lock.release()
        if (kind, action) == ("hand_eye", "save_accuracy"):
            if not self._mission_command_lock.acquire(blocking=False):
                raise RuntimeError("启动、示教或前往请求正在处理")
            try:
                with self._workcell_lock:
                    before = read_doc(WORKCELL_POSES_FILE)
                    patch = control_patch(before, body.get("values"))
                    if self._mission_busy() or self._pose_owner is not None:
                        raise RuntimeError("比赛或示教执行中，暂不可改参数")
                    update_file(WORKCELL_POSES_FILE, patch, expected=before)
                    return dict(ok=True, speed_accuracy=speed_controls({**before, **patch}))
            finally:
                self._mission_command_lock.release()

        if (kind, action) in (("below_grab", "save_config"), ("ring_slot", "save")):
            # Saving parameters needs the command mutex, but no arm or bus lease.
            if not self._mission_command_lock.acquire(blocking=False):
                raise RuntimeError("启动、示教或前往请求正在处理")
            try:
                with self._workcell_lock:
                    poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE,
                                                live=self._static_read_arm_state())
                    if kind == "below_grab":
                        patch = self._teach_below(action, body, poses, current=None)
                    else:
                        idx = _pick_ring_id(body.get("ring_id"))
                        patch = self._teach_ring(action, body, poses, idx, current=None)
                    if self._mission_busy():
                        raise RuntimeError("比赛执行中或任务状态已过期")
                    update_file(WORKCELL_POSES_FILE, patch)
                    return dict(ok=True, **patch)
            finally:
                self._mission_command_lock.release()

        def run():
            # _pose_job clears the previous stop when it obtains the lease.
            # A stop that arrived DURING acquisition must still cancel us.
            if generation is not getattr(self, "_pick_generation", None):
                self._pose_stop.set()
                raise RuntimeError("已请求停止")
            if kind == "hand_eye":
                return self._eye_job(action, body)
            return self._execute_pick(kind, action, body)

        return self._pose_job(run)

    def _teach_below(self, action, body, poses, current):
        cfg = poses.below_grab
        if action == "save_config":
            data = body.get("values", body.get("config", body))
            if not isinstance(data, dict) or not any(k in data for k in BELOW_TUNING):
                raise ValueError("缺少解算参数")
            cfg = BelowGrabConfig(**(asdict(cfg) | {k: data[k] for k in BELOW_TUNING if k in data}))
        elif action == "teach_grab_z":
            cfg.grab_z_mm, cfg.grab_z_saved = current["z"], True
        else:
            color = _pick_color(body.get("color"))
            items = fresh_materials(self._pick_materials(), time.monotonic())
            hits = [m for m in items if m["color_id"] == color]
            if not hits and len(items) == 1:
                hits = items
            if len(hits) != 1:
                raise ValueError("请切到物料识别并确保所选颜色只有一个新鲜色块")
            cfg.target_u, cfg.target_v = hits[0]["center_x"], hits[0]["center_y"]
            cfg.uv_saved = True
        patch = {"below_grab": asdict(cfg.validate(poses.limits))}
        if action == "teach_grab_z":
            patch["turntable_grab_z"] = cfg.grab_z_mm
        return patch

    def _teach_ring(self, action, body, poses, idx, current):
        row = poses.ring_slots[idx]
        taught = poses.ring_slots_saved[idx]
        explicit = poses.ring_stack_z_saved[idx]
        if action == "teach_layer1":
            row.x, row.r, row.work_z = current["x"], current["r"], current["z"]
            if not explicit:
                row.stack_z = min(poses.limits["z"]["max_limit"], row.work_z + 60.)
            taught = True
        elif action == "teach_stack_z":
            row.stack_z, explicit = current["z"], True
        else:
            data = body.get("values", body)
            names = ("x", "r", "work_z", "stack_z", "safe_z")
            if not isinstance(data, dict) or not all(k in data for k in names):
                raise ValueError("请输入完整的环位坐标和高度")
            row = SlotPose(**{k: checked(k if k in ("x", "r") else "z", data[k], poses.limits)
                              for k in names})
            taught = explicit = True
        if action in ("teach_layer1", "teach_stack_z"):
            row.safe_z = max(row.safe_z, poses.limits["z"]["safe"], row.work_z, ring_height(row, True))
        for stacked in (False, True):
            checked_ring(row, poses.limits, stacked=stacked)
        return dict(ring_slots={str(idx): asdict(row)}, ring_slots_saved={str(idx): taught},
                    ring_stack_z_saved={str(idx): explicit})

    def _read_hand_rings(self):
        with self._lock:
            return dict(getattr(self, "_hand_rings", {}) or {})

    def _ring_pixels(self, poses, stacked):
        # Ground trials can use the locked P0 of the solved model. Never use
        # a later, unbound scan or a PX exposure taken before returning home.
        camera = camera_status(poses)
        reference = None if camera["enabled"] else getattr(poses, "hand_eye_reference", None)
        saved = ()
        if not stacked and isinstance(reference, dict) and reference:
            saved = tuple(reference.get("ring_centers_px") or ())
            if getattr(self, "vision_mode", None) != "ring_station":
                return saved
        obs = self._read_hand_rings()
        from r1_mission.camera_ops_extrinsic import OuterRings
        outer = (stacked and camera["enabled"] and camera.get("outer_for_stack")
                 and obs.get("layer") == "rings")
        if (obs.get("layer") != ("stacking" if stacked and not outer else "rings")
                or not obs.get("stable") or not obs.get("detected") or obs.get("partial")
                or not 0 <= time.monotonic()-obs.get("captured", 0.) < .6):
            return saved
        try:
            live = arm_positions(self._static_read_arm_state(), time.monotonic())
        except RuntimeError:
            return saved
        z = view_pose(poses, "stacking" if stacked else "rings")["z"]
        if (z is None or abs(live["z"]-z) > .5 or ((reference or camera["enabled"]) and
                any(abs(live[k]-getattr(poses.place_view, k)) > .8 for k in "xr"))):
            return saved
        pixels = tuple(obs.get("centres", ()))
        if outer and len(pixels) == 3:
            return OuterRings(pixels)
        return pixels if len(pixels) == 3 else saved

    def _eye_job(self, action, body):
        if reason := self._pose_start_blocker():
            raise RuntimeError(reason)
        with self._workcell_lock:
            before = read_doc(WORKCELL_POSES_FILE)
            live = self._static_read_arm_state()
            limits = self._pose_limits()
            if action == "teach_z":
                key = body.get("key")
                if key not in Z_KEYS:
                    raise ValueError("工作高度名称无效")
                current = arm_positions(live, time.monotonic())
                # Correct only the live encoder reading, never a commanded Z.
                z, top = current["z"], limits["z"]["max_limit"]
                if -.25 <= z < 0.:
                    z = 0.
                elif top < z <= top + .25:
                    z = top
                patch = work_z_patch(before, limits, key, z, taught=current)
                z = patch[key]
                if reason := self._pose_motion_blocker():
                    raise RuntimeError(reason)
                update_file(WORKCELL_POSES_FILE, patch)
                return dict(ok=True, key=key, z=z)
            if action not in ("calibrate", "scan_rings", "single_drop", "bind_ring", "calibrate_three_ring_drop"):
                raise ValueError("未知手眼操作")
            poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE, live=live)
            initial_view = {k: getattr(poses.place_view, k) for k in "xrz"}
            scan = before.get("hand_eye_scan")
        if self._read_servo_status()[1].get("active"):
            raise RuntimeError("请先退出夹爪标定")
        if self._gate_feedback(time.monotonic()) != limits["z"]["safe"]:
            raise RuntimeError("R 旋转联锁未同步")
        arm = ArmWorkcellExecutor(poses, partial(self._pose_send, linked=True),
                                   self._static_read_arm_state, self._read_servo_status,
                                   stop_requested=self._pose_motion_blocker)
        arm.require_live_gripper = True
        def mode(name):
            reply = self.set_vision_mode(dict(mode=name, reset_history=name != "idle")) or {}
            active = reply.get("active_mode", reply.get("mode"))
            pickup = ("material", "material_pickup")
            accepted = pickup if name in pickup else (name,)
            if reply.get("ok") is False or active not in accepted:
                raise RuntimeError(f"视觉模式未切换（请求 {name}，实际 {active}）")
        def progress(n, label):
            if action == "scan_rings":
                self._eye_step = f"① {label}"
            elif action == "calibrate_three_ring_drop":
                self._eye_step = f"三环精校 {n}/6 · {label}"
            elif action == "single_drop":
                self._eye_step = f"② {n}/3 · {label}"
            else:
                self._eye_step = f"点 {n}/4 · {label}"

        def check_save():
            arm._check_stop()
            view = self._effective_doc()["place_view"]
            if (read_doc(WORKCELL_POSES_FILE) != before or self._pose_limits() != limits
                    or any(view.get(k) != initial_view[k] for k in initial_view)):
                raise RuntimeError("标定期间位姿或限位已改变，未保存")

        self._eye_step = "检查夹爪与安全高度"
        try:
            color = body.get("color", 0)
            if action == "scan_rings":
                scan = scan_rings(arm, self._read_hand_rings, mode, progress)
                with self._workcell_lock:
                    check_save()
                    update_file(WORKCELL_POSES_FILE, {"hand_eye_scan": scan}, expected=before,
                                replace_keys=("hand_eye_scan",))
                self._eye_step = "① 扫描已保存，请选择单次放料或空爪对环"
                return dict(ok=True, hand_eye_scan=scan)
            if action == "calibrate":
                model = calibrate(arm, color, self._pick_materials, mode, progress)
                reference = None
            else:
                validate_scan(scan, poses)
                reference = dict(view_pose=initial_view, ring_centers_px=scan["ring_centers_px"])
                if action == "calibrate_three_ring_drop":
                    model, report = calibrate_three_ring_drop(
                        arm, scan, color, self._pick_materials, mode, progress,
                        read_rings=self._read_hand_rings, tray_idx=body.get("tray_idx", 0))
                    reference = fine_reference(poses, model, report)
                elif action == "single_drop":
                    model = calibrate_single_drop(arm, scan, color, self._pick_materials, mode, progress)
                else:
                    # Read only. Do not invoke the executor's TIMEOUT recovery on a bind.
                    idx = _pick_ring_id(body.get("ring_id", 2))
                    arm._check_stop()
                    current = arm_positions(self._static_read_arm_state(), time.monotonic())
                    for k in "xrz":
                        if not limits[k]["min_limit"]-.5 <= current[k] <= limits[k]["max_limit"]+.5:
                            raise ValueError(f"{k.upper()} 实测超出标定区间")
                    model = solve_from_scan_and_ring(scan, idx, current["x"], current["r"])
            with self._workcell_lock:
                check_save()
                poses.hand_eye = asdict(model)
                poses.hand_eye_reference = reference or {}
                layout = getattr(self, "layout", None)
                solutions = ring_preview(poses, pixels=reference["ring_centers_px"] if reference else (),
                                         layout=layout)
                def check_plans(plans, origin):
                    for key, hit in plans.items():
                        if "error" in hit:
                            raise ValueError(f"{origin}{key} 号环预解失败，未保存 · {hit['error']}")
                check_plans(solutions, "")
                # P0 can differ from the competition reference. Check every
                # currently bound station too. An absent/stale profile cannot
                # grant readiness, but must not prevent first-time P0 binding.
                for stacked, layer in ((False, "rings"), (True, "stacking")):
                    if not stacked and not reference:
                        continue
                    try:
                        mapping_from(poses.visual_docs.get(layer) or {}, layer, view_pose(poses, layer))
                    except CalibrationError:
                        continue
                    check_plans(ring_preview(poses, stacked, layout=layout),
                                "码垛基准 " if stacked else "地面基准 ")
                if station_docs(WORKCELL_POSES_FILE) != poses.visual_docs:
                    raise RuntimeError("标定期间工位基准已改变，未保存")
                arm._check_stop()
                patch = {"hand_eye": poses.hand_eye}
                if reference or "hand_eye_reference" in before:
                    patch["hand_eye_reference"] = reference
                update_file(WORKCELL_POSES_FILE, patch, expected=before,
                            replace_keys=("hand_eye", "hand_eye_reference"), before_replace=arm._check_stop)
            if action == "calibrate_three_ring_drop":
                self._eye_step = f"三环已保存 · 独立验放最大偏差 {report['max_mm']:.2f} mm"
                return dict(ok=True, hand_eye=poses.hand_eye, rings=solutions, three_ring_drop=report)
            self._eye_step = "点 4/4 · 拟合已保存" if not reference else "② 夹爪中心已解算并保存"
            return dict(ok=True, hand_eye=poses.hand_eye, rings=solutions)
        except Exception as exc:
            self._eye_step = f"已中止 · {exc}"
            raise

    def _execute_pick(self, kind, action, body):
        if reason := self._pose_start_blocker():
            raise RuntimeError(reason)
        live = self._static_read_arm_state()
        current = arm_positions(live, time.monotonic()) if action.startswith("teach") else None
        below = kind == "below_grab"
        if not below:
            idx = _pick_ring_id(body.get("ring_id"))
        with self._workcell_lock:
            poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE, live=live)
            patch = None
            if below and action in ("teach_uv", "teach_grab_z"):
                patch = self._teach_below(action, body, poses, current)
            elif not below and action in ("teach_layer1", "teach_stack_z"):
                patch = self._teach_ring(action, body, poses, idx, current)
            if patch:
                if reason := self._pose_motion_blocker():
                    raise RuntimeError(reason)
                update_file(WORKCELL_POSES_FILE, patch)
                return dict(ok=True, **patch)
        coarse = not below and action == "coarse_move"
        if not coarse and action not in (("dry_run", "pick_to_tray") if below else ("test_place", "test_pick")):
            raise ValueError("未知抓放操作")
        if not coarse:
            slot = slot_index(body.get("tray_idx", body.get("slot")))
            poses.tray_turntable.require(poses.limits, (slot,))
        if self._read_servo_status()[1].get("active"):
            raise RuntimeError("请先退出夹爪标定并等待锁力确认")
        if self._gate_feedback(time.monotonic()) not in (None, poses.limits["z"]["safe"]):
            raise RuntimeError("R 轴旋转门槛未同步")
        arm = ArmWorkcellExecutor(poses, partial(self._pose_send, linked=True), self._static_read_arm_state,
                                   self._read_servo_status, stop_requested=self._pose_motion_blocker)
        arm.require_live_gripper = True
        try:
            arm._position()
            if coarse:
                return self._coarse_ring(arm, idx)
            details = {}
            if below:
                motion_first = body.get("require_motion_first", False)
                if type(motion_first) is not bool:
                    raise ValueError("require_motion_first 必须为布尔值")
                details = self._test_below(arm, slot, _pick_color(body.get("color")), action == "dry_run",
                                           require_motion_first=motion_first)
            else:
                if not poses.hand_eye and not poses.ring_slots_saved[idx]:
                    raise ValueError(f"请先示教 {idx} 号环一层位")
                stacked = body.get("stacked", False)
                if not isinstance(stacked, bool):
                    raise ValueError("请选择一层或二层")
                if poses.hand_eye:
                    arm._rings = {stacked: self._ring_pixels(poses, stacked)}
                    if camera_active(poses) and not arm._rings[stacked]:
                        raise ValueError("单环试验要求本次完整三环实测，禁止使用地图预估动作")
                    warnings = calibration_warnings(poses, poses.visual_docs)
                    for layer in (("rings", "stacking") if stacked else ("rings",)):
                        if layer in warnings:
                            raise ValueError(warnings[layer])
                    trial = ring_preview(poses, stacked, arm._rings[stacked],
                                         layout=getattr(self, "layout", None))[str(idx)]
                    if "error" in trial:
                        raise ValueError(trial["error"])
                    if trial["step_mm"]:
                        raise ValueError(f"{idx} 号环需直行 {trial['step_mm']:+.2f} mm 补行程。"
                                         "单环试验无 OPS 对准原点，已禁止动作，请在比赛工位流程执行。")
                if action == "test_place":
                    arm.place_tray_to_ring(slot, idx, stacked=stacked)
                else:
                    arm.pick_ring_to_tray(idx, slot, stacked=stacked)
                arm.move_to_place_view(stacked=stacked)
            return dict(ok=True, action=action, tray_idx=slot, **details)
        except Exception:
            arm.stop_issued_axes()
            raise

    def _coarse_ring(self, arm, idx):
        poses = arm.poses
        model_for(poses)
        arm._rings = {False: self._ring_pixels(poses, False)}
        row, _ = arm._ring_target(idx, False)
        arm.move_xr(row.x, row.r, poses.auto_safe_z)
        return dict(ok=True, action="coarse_move", ring_id=idx, x_mm=row.x, r_deg=row.r)

    def _test_below(self, arm, slot, color, dry_run, *, require_motion_first=False):
        poses = arm.poses
        solver = prepare_below(poses, dry_run=dry_run)
        # Only a pre-scan UV hover retains the old one-frame bench workflow.
        legacy_hover = dry_run and solver.mode == "legacy_uv" and not require_motion_first

        def motion_guard():
            if reason := self._pose_motion_blocker():
                raise RuntimeError(reason)

        def check():
            motion_guard()
            if not legacy_hover and not self._at_turntable_view(poses):
                raise RuntimeError("请先回转盘观测位并确认停稳")

        def mode(name):
            reply = self.set_vision_mode(dict(mode=name, reset_history=name != "idle"))
            active = (reply or {}).get("active_mode", (reply or {}).get("mode"))
            names = ("idle",) if name == "idle" else ("material", "material_pickup")
            if reply is None and solver.plane:
                active = getattr(self, "vision_mode", None)
            if (reply or {}).get("ok") is False or ((reply is not None or solver.plane) and active not in names):
                raise RuntimeError(f"视觉模式未切换（请求 {name}，实际 {active}）")

        check()
        # The mode service resets the live outer-circle history. Freeze a
        # validated snapshot before switching, just as a station session does.
        circle = self._live_pick_circle(poses)
        if circle is None:
            mapping = self._pick_mapping(self._effective_doc(), "turntable")
            circle = (*mapping.ref, mapping.radius)
        active = getattr(self, "vision_mode", None) in ("material", "material_pickup")
        hit = None
        if not require_motion_first and (legacy_hover or (dry_run and active)):
            items = self._pick_materials()
            if legacy_hover or any(m["color_id"] == color for m in fresh_materials(items, time.monotonic())):
                hit = preview_below(poses, circle, items, color, time.monotonic())
                if not hit["ok"]:
                    raise RuntimeError(hit["status"] + (" " + hit["reason"] if hit.get("inside") else ""))
        owned = False

        def release():
            nonlocal owned
            if owned:
                mode("idle")
                owned = False

        def update(message):
            self._below_wait = message

        try:
            if hit is None:
                if not active:
                    owned = True
                    mode("material_pickup" if solver.plane else "material")
                hit = wait_below(poses, circle, color, self._pick_materials, check,
                                 time.monotonic, time.sleep, COLOR_NAMES[color],
                                 require_motion_first=require_motion_first, status=update)
            if not require_motion_first or dry_run:
                release()
            check()
            if not 0 <= time.monotonic() - hit["captured"] < .6:
                raise RuntimeError("物料画面已过期，已取消动作")
            descent = None
            if require_motion_first and not dry_run:
                descent = DescentCheck(arm, hit, color, self._pick_materials, motion_guard,
                                       time.monotonic, time.sleep, release)
                descent.before_move()
            update("已确认目标，正在执行试抓" if not dry_run else "已确认目标，正在空跑")
            arm.pick_below_uv_to_tray(hit["u"], hit["v"], slot, dry_run=dry_run,
                                      pre_descent_check=descent)
            return {key: hit[key] for key in ("motion_reason", "wait_s", "dwell_s", "frames") if key in hit}
        finally:
            update("")
            release()

    def workcell_pose_command(self, body):
        action, name = body.get("action"), body.get("pose")
        stacked = body.get("use_stack_z", False)
        if (name not in NAMES or action not in ("save", "teach", "go")
                or not isinstance(stacked, bool) or (stacked and name != "place_view")):
            raise ValueError("未知位姿或操作")
        if action == "save":
            values = body.get("values", body)
            fields = ("stack_z",) if stacked else ("z", "x", "r")
            if not isinstance(values, dict) or not all(k in values for k in fields):
                raise ValueError("请填写所有坐标")
            keys = ("stack_z",) if stacked else (("z", "x", "r", "stack_z")
                                               if name == "place_view" else ("z", "x", "r"))
            return self.save_workcell_poses({name: {k: values[k] for k in keys if k in values}})
        return self._pose_job(lambda: self._execute_pose(action, name, stacked))

    def _pose_job(self, run, *, calibration_session=False):
        if not self._mission_command_lock.acquire(blocking=False):
            raise RuntimeError("启动、示教或前往请求正在处理")
        try:
            with self._arm_track_io_lock:
                lease = getattr(self, "_tray_lease", None) if calibration_session else None
                if lease is None:
                    lease = try_bus()
                if lease is None:
                    raise RuntimeError("比赛任务占用总线")
                if calibration_session:
                    self._tray_lease = lease
                self._pose_stop.clear()
                self._pose_owner = threading.get_ident()
                try:
                    return run()
                finally:
                    self._pose_owner = None
                    if not calibration_session or not self.tray_cal.is_active():
                        lease.close()
                        if calibration_session:
                            self._tray_lease = None
        finally:
            self._mission_command_lock.release()

    def _execute_pose(self, action, name, stacked):
        if reason := self._pose_start_blocker():
            raise RuntimeError(reason)
        live = self._static_read_arm_state()
        if action == "teach":
            current = arm_positions(live, time.monotonic())
            taught = dict(stack_z=current["z"], x=current["x"], r=current["r"]) if stacked else current
            return self.save_workcell_poses({name: taught})
        if self._gate_feedback(time.monotonic()) not in (None, self._rotate_gate()):
            raise RuntimeError("F429 旋转高度尚未同步，请核对 R 轴回读")
        opens_gripper = action == "legacy_view" or name in ("turntable_view", "place_view")
        if opens_gripper and self._read_servo_status()[1].get("active"):
            raise RuntimeError("请先退出夹爪标定并等待锁力确认")
        poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE,
                                    live=live, selected=name, require_saved=True)
        arm = ArmWorkcellExecutor(poses, self._pose_send, self._static_read_arm_state,
                                   self._read_servo_status, stop_requested=self._pose_motion_blocker)
        arm.require_live_gripper = True
        try:
            if action == "legacy_view":
                # Private compatibility endpoint for earlier, explicitly saved snapshots.
                target = view_pose(read_doc(WORKCELL_POSES_FILE),
                                   "turntable" if name == "turntable_view" else "stacking" if stacked else "rings")
                from r1_mission.arm_executor import AxisPose
                arm.move_to_pose(AxisPose(**target))
                arm.ensure_gripper_open()
            elif name == "place_view":
                arm.move_to_place_view(stacked=stacked)
            elif name == "turntable_view":
                arm.move_to_turntable_view()
            elif name == "qr_view":
                arm.move_to_qr_view()
            elif name == "travel":
                arm.move_to_travel()
            else:
                arm.move_to_pose(getattr(poses, name))
        except Exception:
            for axis in arm._sent:
                try:
                    self._send_arm_command({"op": 3, "axis": axis})
                except Exception as exc:
                    self._log(f"axis {axis} stop error {exc}")
            raise
        return self.get_workcell_poses()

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
        gate = self._rotate_gate()
        if z_pos < gate:
            raise RuntimeError(f"z_below_rotate_safe_height ({z_pos:.2f}mm < {gate:g}mm)")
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
        """Use the same height on entry and while waiting for Z."""
        gate = self._rotate_gate()
        z_tgt = max(gate, float(z_target))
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
        if cur_z >= gate:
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
            if not r_sent and z_pos >= gate:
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
            tray_action=self._visual_tray,
            stop_arm_axes=self._static_stop_arm_axes,
            read_chassis_stopped=self._servo_chassis_stopped,
            read_arm_tuning=self._read_saved_arm_tuning,
            log_fn=self._log,
        )
        doc = self._read_workcell_doc()
        tt_view = doc.get("turntable_view") or {}
        legacy_sp = doc.get("static_pick_tray") or {}
        saved = dict(doc.get("chassis_arm_servo") or {})
        merged: dict = {}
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
                "grip_speed",
            ):
                if k in legacy_sp and legacy_sp[k] is not None:
                    merged[k] = legacy_sp[k]
        merged.update(saved)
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
            now = time.monotonic()
            if self.odom is None or now - self.odom_received_at > .20:
                return False
            v = self.odom.twist.twist
            return chassis_quiet(self.diagnostic_values, now - self.diagnostic_received_at,
                                 (v.linear.x, v.linear.y, v.angular.z))

    def _servo_publish_cmd_vel(self, vx_mm_s: float, vy_mm_s: float, wz_deg_s: float) -> None:
        twist = Twist()
        vx = float(vx_mm_s)
        vy = float(vy_mm_s)
        wz = float(wz_deg_s)
        twist.linear.x = (vx / 1000.0) if math.isfinite(vx) else 0.0
        twist.linear.y = (vy / 1000.0) if math.isfinite(vy) else 0.0
        twist.angular.z = math.radians(wz) if math.isfinite(wz) else 0.0
        self.cmd_pub.publish(twist)

    def _persist_chassis_arm_servo(self, *, sync_turntable_view: bool = False) -> None:
        cfg = self.chassis_arm_servo.status()["config"]
        payload: dict = {"chassis_arm_servo": cfg}
        if sync_turntable_view:
            payload["turntable_view"] = {
                "x": float(cfg["observe_x_mm"]),
                "r": float(cfg["observe_r_deg"]),
                "z": float(cfg["observe_z_mm"]),
            }
        else:
            # Do not overwrite a taught observation when saving unrelated legacy PID settings.
            view = read_doc(WORKCELL_POSES_FILE).get("turntable_view") or {}
            for k, key in (("z","observe_z_mm"), ("x","observe_x_mm"), ("r","observe_r_deg")):
                if k in view:
                    cfg[key] = view[k]
        self.save_workcell_poses(payload)

    def chassis_arm_servo_command(self, body: dict) -> dict:
        action = str(body.get("action", "status")).strip().lower()
        if action == "status":
            return {"ok": True, "chassis_arm_servo": self.chassis_arm_servo.status()}
        if action == "stop":
            st = self.chassis_arm_servo.stop("user_stop")
            return {"ok": True, "chassis_arm_servo": st}
        if self._pose_owner is not None or self._mission_busy():
            raise RuntimeError("比赛或机械臂位姿切换中")
        if action == "teach_observe":
            st = self.chassis_arm_servo.teach_observe_pose(self._static_read_arm_state())
            self._persist_chassis_arm_servo(sync_turntable_view=True)
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_start_pose":
            st = self.chassis_arm_servo.teach_start_pose(self._static_read_arm_state())
            self._persist_chassis_arm_servo()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "teach_tray":
            result = self.tray_command({"action": "teach_load_pose"})
            return dict(result, chassis_arm_servo=self.chassis_arm_servo.status())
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
        if action in ("go_observe", "start"):
            # Reject invalid legacy heights, even when the editor can show
            # them for repair after a soft-limit change.
            checked_pose("turntable_view", self._effective_doc()["turntable_view"], self._pose_limits())
        if action == "go_observe":
            self._ensure_tray_cal_exited()
            with self._arm_track_io_lock:
                self.arm_auto_home.abort("switched_to_go_observe")
            st = self.chassis_arm_servo.start_go_observe()
            return {"ok": True, "chassis_arm_servo": st}
        if action == "preview_tray":
            self._tray_editable()
            self._ensure_tray_cal_exited()
            slot_arg = body.get("tray_slot", body.get("slot"))
            slot_val = None if slot_arg is None else slot_index(slot_arg)
            st = self.chassis_arm_servo.start_preview_tray(slot=slot_val)
            return {"ok": True, "chassis_arm_servo": st}
        if action == "start":
            self._tray_editable()
            self._ensure_tray_cal_exited()
            mode = str(body.get("mode", "full_grab")).strip().lower()
            color_raw = body.get("color", 4)
            color_val = 0 if str(color_raw) == "0" else resolve_color_id(color_raw)
            slot_arg = body.get("tray_slot", body.get("slot"))
            slot_val = None if slot_arg is None else slot_index(slot_arg)
            place_arg = body.get("place_in_tray")
            place_val = None if place_arg is None else bool(place_arg)
            count_arg = body.get("grab_count", body.get("count"))
            count_val = None if count_arg is None else integer(count_arg, "连抓数量", 3)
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

    def _init_tray_cal(self):
        self._tray_lease = None
        self.tray_cal = TrayCalController(
            send_arm_cmd=self._send_arm_command, read_servo_status=self._read_servo_status,
            load_tray_config=lambda: self._tray().document(),
            save_tray_config=self._save_ticks, gripper_id=1, require_lock_ack=True, log_fn=self._log)

    def _tray(self):
        return parse_tray(self._effective_doc().get("tray_turntable", {}),
                          self._pose_limits())

    def _save_ticks(self, data):
        # Calibration never writes a cached arm pose back over a later teaching.
        patch = {k: data[k] for k in ("slot_positions", "captured_mask",
                 "step_deg", "direction", "base_tick", "calibration_mode") if k in data}
        self._write_tray(patch)

    def _write_tray(self, patch):
        with self._workcell_lock:
            patch = dict(patch, enabled=True, servo_id=2)
            change = {"tray_turntable": patch}
            if "work_z" in (patch.get("load_pose") or {}):
                change["tray_work_z"] = patch["load_pose"]["work_z"]
                work_heights(merge(read_doc(WORKCELL_POSES_FILE), change), self._pose_limits())
            update_file(WORKCELL_POSES_FILE, change)
            self.tray_cal.sync_from_config(self._tray().document())

    def _guard_tray(self, *, linked=False):
        tt, limits = self._tray(), self._pose_limits()
        live = self._static_read_arm_state()
        tt.guard(live, time.monotonic(), limits, linked=linked)

    def _ensure_tray_cal_exited(self, *, force=False):
        if self.tray_cal.is_active() or force:
            self.tray_cal.exit(force=force)
            if self._tray_lease is not None:
                self._tray_lease.close()
                self._tray_lease = None

    def _tray_reply(self, **extra):
        selected = self._selected_slot()
        tt = dict(self._tray().document(), selected_tray_slot=selected)
        return dict(ok=True, tray_turntable=tt, selected_tray_slot=selected,
                    tray_cal=self.tray_cal.status(), slot_positions=tt["slot_positions"],
                    servo_id=2, speed=tt["speed"], **extra)

    def _tray_editable(self):
        if (self._mission_busy() or self._bench_active() or self._pose_owner is not None
                or self.chassis_arm_servo.is_active() or self.arm_auto_home.is_active()):
            raise RuntimeError("请先结束比赛、回零、对准或抓取")

    def tray_cal_command(self, body):
        action = str(body.get("action", "status")).strip().lower()
        if action == "status":
            return self._tray_reply()
        if action == "exit":
            if self.tray_cal.is_active():
                self._ensure_tray_cal_exited()
            else:
                self._tray_editable()
                self._pose_job(lambda: self._ensure_tray_cal_exited(force=True))
            return self._tray_reply()
        self._tray_editable()
        if action == "configure_indexing":
            self.tray_cal.configure_indexing(body.get("step_deg", 60), body.get("direction", 1))
        elif action == "clear":
            self.tray_cal.clear()
        else:
            def sample():
                if reason := self._pose_start_blocker(calibrating=True):
                    raise RuntimeError(reason)
                self._guard_tray()
                if not self.tray_cal.is_active() and self._read_servo_status()[1].get("active"):
                    raise RuntimeError("请先退出夹爪标定")
                if action == "enter":
                    if integer(body.get("servo_id", 2), "托盘 ID", 253) != 2:
                        raise ValueError("托盘仅允许 ID=2")
                    if self.tray_cal.is_active():
                        raise RuntimeError("已在释力对准，请先退出锁力")
                    self.tray_cal.enter(servo_id=2)
                elif action == "set_midpoint":
                    self.tray_cal.set_midpoint()
                elif action in ("capture", "capture_slot"):
                    self.tray_cal.capture_slot(body.get("slot"))
                elif action == "capture_base":
                    self.tray_cal.capture_base(body.get("step_deg"), body.get("direction"))
                else:
                    raise ValueError("未知托盘标定动作")
            self._pose_job(sample, calibration_session=True)
        return self._tray_reply()

    def _visual_tray(self, slot, action, cancel):
        if action == "check":
            if self._read_servo_status()[1].get("active"):
                raise RuntimeError("请先退出夹爪标定")
            self._tray().require(self._pose_limits(), (slot,))
            return
        if cancel.is_set():
            raise RuntimeError("user_stop")
        self._ensure_tray_cal_exited()
        self._pose_job(lambda: self._execute_tray(action, slot, {}, cancel))

    def _execute_tray(self, action, slot, body, cancel=None):
        if reason := self._pose_start_blocker(visual=cancel is not None):
            raise RuntimeError(reason)
        if self._read_servo_status()[1].get("active"):
            raise RuntimeError("请先退出夹爪标定并等待锁力确认")
        limits = self._pose_limits()
        live = self._static_read_arm_state()
        if action in ("teach_load_pose", "teach_load_safe_z", "save_load_pose"):
            current = arm_positions(live, time.monotonic())
            lp = self._tray().load_pose
            if action == "teach_load_pose":
                data = dict(x=current["x"], r=current["r"], work_z=current["z"],
                            safe_z=max(limits["z"]["safe"], lp.safe_z, current["z"]))
            elif action == "teach_load_safe_z":
                data = dict(asdict(lp), safe_z=current["z"])
            else:
                data = body.get("values", body.get("load_pose", body))
            if not isinstance(data, dict):
                raise ValueError("请输入完整的装料位")
            pose = checked_load(data, limits)
            if action == "teach_load_safe_z":
                self._write_tray({"load_pose": {"safe_z": pose.safe_z, "saved": lp.saved}})
            else:
                self._write_tray({"load_pose": asdict(pose)})
            return {}
        if self._gate_feedback(time.monotonic()) not in (None, limits["z"]["safe"]):
            raise RuntimeError("R 轴旋转门槛未同步")
        poses = load_workcell_poses(WORKCELL_POSES_FILE, calibration_path=ARM_CAL_FILE,
                                    selected="tray_turntable", live=live)

        def stopped():
            if cancel is not None and cancel.is_set():
                return "user_stop"
            return self._pose_motion_blocker()

        send = partial(self._pose_send, linked=action != "move")
        arm = ArmWorkcellExecutor(poses, send, self._static_read_arm_state,
                                   self._read_servo_status, stop_requested=stopped)
        arm.require_live_gripper = True
        try:
            if action == "move":
                target = (tick(body["pos"]) if body.get("pos") is not None
                          else poses.tray_turntable.target(slot))
                arm.rotate_tray(target, body.get("speed"))
                if body.get("speed") is not None:
                    self._write_tray({"speed": integer(body["speed"], "托盘速度", 4095)})
                return dict(pos=target, slot=slot)
            arm._position()
            arm.tray_action(slot, action)
            return dict(slot=slot)
        except Exception:
            arm.stop_issued_axes()
            raise

    def tray_command(self, body):
        action = str(body.get("action", "move")).strip().lower()
        self._tray_editable()
        if integer(body.get("servo_id", 2), "托盘 ID", 253) != 2:
            raise ValueError("托盘仅允许 ID=2")
        slot = None if body.get("slot") is None else slot_index(body["slot"])
        if action == "select_slot":
            self.chassis_arm_servo.select_tray_slot(slot)
        elif action == "set_slot":
            pos = tick(body.get("pos", body.get("tick")))
            self.tray_cal.set_slot(slot, pos)
            return self._tray_reply(slot=slot, pos=pos)
        elif action == "set_speed":
            self._write_tray({"speed": integer(body.get("speed"), "托盘速度", 4095)})
        elif action in ("move", "teach_load_pose", "teach_load_safe_z", "save_load_pose",
                        "go_safe", "go_work", "test_place", "test_pick"):
            self._ensure_tray_cal_exited()
            info = self._pose_job(lambda: self._execute_tray(action, slot, body))
            return self._tray_reply(**info)
        else:
            raise ValueError("未知托盘操作")
        return self._tray_reply()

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
        return self.ops_controls.single(str(body.get("command", "")).strip())

    def motor_command(self, body: dict) -> dict:
        if body.get("action") == "position_scale":
            return self.ops_controls.save(body, legacy=True)
        if body.get("action") == "reinit":
            return self.ops_controls.reinit()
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
        ops_status = self.ops_controls.status() if hasattr(self, "ops_controls") else {}
        try:
            tray = self._tray_view(read_doc(WORKCELL_POSES_FILE), self._pose_limits())
        except (ValueError, OSError, TypeError) as exc:
            tray = dict(error=str(exc), enabled=False, selected_tray_slot=self._selected_slot())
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
                "shell_yaw": (round((display_yaw_deg - ops_status.get("ops_mount_yaw_deg", 0.)
                                     + 180.) % 360. - 180., 2)
                              if display_yaw_deg is not None else None),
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
                "ops_calibration": ops_status,
                "tray_turntable": tray,
                "selected_tray_slot": tray["selected_tray_slot"],
                "phase": phase,
                "error": message if phase == "error" else "",
                "zone": self.selected_zone or None,
                "route_id": self.route_id,
                "stage": mission.stage if mission is not None else "",
                "plan": self._plan_summary(),
                "execution_ready": not execution_blocker,
                "execution_blocker": execution_blocker,
                "mission_options": {
                    **getattr(self, "_mission_options", dict.fromkeys(ALIGN_PARAMETERS)),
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
                    "arm_auto_home": self._home_status(),
                    "chassis_arm_servo": self.chassis_arm_servo.status(),
                    "tray_cal": tray_cal_status,
                    "tray_turntable": tray,
                    "gripper_cal_saved": dict(self._saved_gripper_cal),
                    "rotate_min_z_feedback": self._gate_feedback(time.monotonic()),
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
        try:
            self._ensure_tray_cal_exited()
        except Exception as exc:
            self._log(f"托盘锁力失败: {exc}")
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
            if url.path == "/api/control/ops_calibration":
                return self._send_json(dict(ok=True, ops_calibration=self.bridge.ops_controls.status()))
            if url.path == ALIGN_ROUTE:
                return self._send_json(self.bridge.align_only_status())
            if url.path == "/api/stream/status":
                self._send_json(self.bridge.stream_status())
                return
            if url.path == "/api/plan":
                self._send_json(
                    {"ok": True, "plan": self.bridge.plan_document()}
                )
                return
            if url.path == "/api/field/layout":
                from .field_api import read
                return self._send_json(read(self.bridge))
            if url.path == "/api/field":
                self._send_json(self.bridge.field_document)
                return
            if url.path == "/api/stations/status":
                self._send_json(self.bridge.station_controls.status())
                return
            if url.path == "/api/workcell/readiness":
                return self._send_json(self.bridge.workcell_readiness(flat.get("color", 1)))
            if url.path == "/api/workcell/poses":
                self._send_json(self.bridge.get_workcell_poses())
                return
            if url.path == "/api/ring_calib/status":
                layer = flat.get("layer", "rings")
                status = self.bridge._hand_session(layer).status()
                status["calibrated"] = self.bridge.station_controls.status()["profiles"][layer]["ready"]
                self._send_json({"ok": True, **status})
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
        path = urllib.parse.urlsplit(self.path).path
        controls = self.bridge.station_controls
        # A stop or lease renewal must never queue behind a motion call.
        # Keep non-motion endpoints (including video) available during a job.
        if path in ("/api/control/stop", "/api/control/estop", "/api/control/disconnect"):
            # Stop immediately even if the client has only sent the headers.
            self.close_connection = True
            return self._post({})
        try:
            body = self._body_json()
            if not isinstance(body, dict):
                raise ValueError("请求必须是 JSON 对象")
        except (ValueError, OSError) as exc:
            return self._send_json({"ok": False, "error": str(exc)}, 400)
        if ((path in PICK_ROUTES and body.get("action") == "stop")
                or path in ("/api/stations/pulse", "/api/stations/cancel", "/api/control/connect")
                or path.startswith("/api/stream/")
                or (path == "/api/control/arm" and body.get("op") in (3, "3"))
                or (path == "/api/control/arm_auto_home" and body.get("action") == "stop")):
            return self._post(body)
        if not controls.http.acquire(blocking=False):
            return self._send_json({"ok": False, "error": "已有控制请求执行中"}, 409)
        try:
            if controls.active:
                return self._send_json({"ok": False, "error": "请先中止工位操作"}, 409)
            if (path.startswith((ALIGN_ROUTE, "/api/ring_calib/", "/api/vision/mode", "/api/control/arm",
                                 "/api/control/chassis_arm_servo", "/api/workcell/",
                                 "/api/control/workcell_pose", "/api/control/ops", "/api/control/motor",
                                 "/api/control/gripper", "/api/control/tray", "/api/control/rotate_limit"))
                    and self.bridge._mission_busy()):
                return self._send_json({"ok": False, "error": "比赛执行中或任务状态已过期"}, 409)
            return self._post(body)
        finally:
            controls.http.release()

    def _post(self, body):
        url = urllib.parse.urlsplit(self.path)
        try:
            if url.path == ALIGN_ROUTE:
                return self._send_json(self.bridge.set_align_only(body.get("enabled")))
            if url.path in ("/api/field/layout", "/api/field/replan", "/api/field/reset"):
                from .field_api import post
                name = url.path.rsplit("/", 1)[-1]
                result = post(self.bridge, "save" if name == "layout" else name, body)
                return self._send_json(result, result.get("status", 200))
            if url.path == "/api/workcell/camera_ops_extrinsic":
                self._send_json(self.bridge.camera_ops_command(body))
            elif url.path == "/api/stations/run":
                self._send_json(self.bridge.station_controls.start(body))
            elif url.path == "/api/stations/pulse":
                self._send_json(self.bridge.station_controls.pulse(body.get("job")))
            elif url.path == "/api/stations/cancel":
                self._send_json(self.bridge.station_controls.cancel(body.get("job")))
            elif url.path == "/api/screen/plan":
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
            elif url.path in PICK_ROUTES:
                self._send_json(self.bridge.workcell_pick_command(url.path.rsplit("/", 1)[1], body))
            elif url.path == "/api/workcell/poses":
                self._send_json(self.bridge.save_workcell_poses(body))
            elif url.path == "/api/control/workcell_pose":
                self._send_json(self.bridge.workcell_pose_command(body))
            elif url.path.startswith("/api/ring_calib/"):
                query = urllib.parse.parse_qs(url.query, keep_blank_values=True)
                if "layer" in query:
                    if "layer" in body and body["layer"] != query["layer"][-1]:
                        raise ValueError("标定图层参数不一致")
                    body["layer"] = query["layer"][-1]
                self._send_json(self.bridge.hand_push(url.path[len("/api/ring_calib/"):], body))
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
            elif url.path == "/api/control/ops_calibration":
                self._send_json(self.bridge.ops_controls.save(body))
            elif url.path == "/api/control/ops_zero":
                self._send_json(self.bridge.ops_controls.zero())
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
        except OpsBusy as exc:
            self._send_json({"ok": False, "error": str(exc)}, 409)
        except Exception as exc:
            status = 409 if url.path in (*PICK_ROUTES, ALIGN_ROUTE) and isinstance(exc, RuntimeError) else 400
            self._send_json({"ok": False, "error": str(exc)}, status)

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
