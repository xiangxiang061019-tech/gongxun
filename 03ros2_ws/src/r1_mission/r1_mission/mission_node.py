#!/usr/bin/env python3
"""Nav2 checkpoint mission manager for the intelligent-transport robot."""

from __future__ import annotations

from contextlib import contextmanager
from itertools import pairwise
import json
import math
import os
from pathlib import Path as FilePath
import struct
import threading
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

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
from r1_interfaces.srv import ArmCommand, SelectStartZone, SetMotionEnabled, SetVisionMode

from .workcell_config import arm_feedback, chassis_quiet, read_doc, try_bus, update_file
from .arm_executor import (
    arm_motor_detail,
    ring_park_height,
    WorkcellPoses,
    ArmWorkcellExecutor,
    DEFAULT_POSES_PATH,
    load_workcell_poses,
)
from .drive_plan import Pose, distance, wrap
from .lattice_plan import LATTICE_RESOLUTION
from .mission_drive import DriveError, MissionDrive, Reading, twist, yaw
from .ops_calibration import OpsDriftCorrector, OpsUpdateConfig, start_yaw_bias_deg
from .ops_startup import refresh_geometry, synchronize
from .ops_settings import stop_problem
from .ops_controller import settings_snapshot
from .run_recorder import (
    BASE_CONTROL_PARAMETERS, SMOOTHER_CONTROL_PARAMETERS, RunRecorder, load_config_snapshot,
)
from .station_ops import StationOpsRunner, station_dwell
from .below_grab import MaterialFrame, valid_material_report
from .task_code import parse_task_code
from .visual_align import DEFAULT_ALIGN_CONFIG_PATH, StationAlignConfig
from .station_calibration import FIXED, RAW, StationStore
from .station_runtime import alignment_views, frame_time, make_session, preflight, station_diag_problem, travel_pose_only
from .station_bench import StationBench

from .mission_definition import (
    Checkpoint,
    MissionDefinition,
    load_mission_definition,
    ops_sequence,
    ops_start,
    startup_scan_poses,
)


STATE_IDLE = 0
STATE_SELECTED = 1
STATE_RUNNING = 2
STATE_WAITING_QR = 3
STATE_COMPLETED = 4
STATE_CANCELED = 5
STATE_ERROR = 6
POSE_SIGNAL_MAX_AGE_S = 2.0

STATE_NAMES = {
    STATE_IDLE: "IDLE",
    STATE_SELECTED: "SELECTED",
    STATE_RUNNING: "RUNNING",
    STATE_WAITING_QR: "WAITING_QR",
    STATE_COMPLETED: "COMPLETED",
    STATE_CANCELED: "CANCELED",
    STATE_ERROR: "ERROR",
}


def map_pose(checkpoint):
    return Pose(checkpoint.x, checkpoint.y, math.radians(checkpoint.yaw_deg))


def _mission_options_path() -> FilePath:
    root = FilePath(os.environ.get("R1_CONFIG_HOME") or FilePath.home() / ".config")
    return root / "r1_mission" / "mission_options.json"


def _load_saved_align_only(path: FilePath | None = None) -> bool:
    try:
        doc = read_doc(_mission_options_path() if path is None else path)
    except Exception:
        return False
    return doc.get("station_align_only") is True


def _save_align_only(enabled: bool, path: FilePath | None = None) -> None:
    update_file(
        _mission_options_path() if path is None else path,
        {"station_align_only": bool(enabled)},
    )


def _arm_axes_online(live: dict | None, now: float) -> bool:
    """True when all 3 arm axes report fresh, non-offline motor telemetry."""
    if not isinstance(live, dict):
        return False
    for i in range(3):
        info = live.get(str(i)) or live.get(i)
        if not isinstance(info, dict):
            return False
        if info.get("motor_ok") is False or str(info.get("state_name") or "") == "OFFLINE":
            return False
        stamp = info.get("rx_mono")
        if stamp is not None:
            try:
                age = now - float(stamp)
            except (TypeError, ValueError):
                return False
            if not 0.0 <= age <= 0.60:
                return False
    return True


class _OdomStats:
    """One run. Measure every callback separately from accepted OPS samples."""
    def __init__(self):
        self._lock = threading.Lock()
        self.count = self.rejected = 0
        self.last = self.valid = None
        self.gap = self.valid_gap = 0.
        self.gap_stage = self.last_rejection = ""

    def record(self, now, stage, rejection):
        with self._lock:
            self.count += 1
            if self.last is not None and now - self.last > self.gap:
                self.gap, self.gap_stage = now - self.last, stage
            self.last = now
            if rejection:
                self.rejected += 1
                self.last_rejection = rejection
            else:
                if self.valid is not None:
                    self.valid_gap = max(self.valid_gap, now - self.valid)
                self.valid = now

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            return dict(odom_count=self.count, odom_accepted_count=self.count - self.rejected,
                        odom_rejected_count=self.rejected, odom_last_rejection=self.last_rejection,
                        odom_max_gap_ms=round(1000*self.gap, 3), odom_max_gap_stage=self.gap_stage,
                        odom_max_valid_gap_ms=round(1000*self.valid_gap, 3),
                        odom_rx_age_ms=None if self.last is None else round(1000*(now-self.last), 3),
                        odom_age_ms=None if self.valid is None else round(1000*(now-self.valid), 3))


class MissionNode(Node):
    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__("r1_mission", parameter_overrides=parameter_overrides)
        default_config = os.path.join(
            get_package_share_directory("r1_mission"),
            "config",
            "mission.yaml",
        )
        self.declare_parameter("mission_file", default_config)
        self.declare_parameter("publish_map_to_odom", False)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ops_local_origin", True)
        self.declare_parameter("ops_reset_ros_yaw_deg", 0.0)
        self.declare_parameter("startup_scan_service", "/r1/startup_scan")
        self.declare_parameter("enable_motion_on_start", False)
        self.declare_parameter(
            "profile_tracking", False,
            ParameterDescriptor(
                description="Use the curvature speed profile and OPS feedback.",
                read_only=True,
            ),
        )
        self.declare_parameter(
            "corridor_controller", "mppi",
            ParameterDescriptor(
                description="Corridor controller: ops or mppi. profile_tracking takes priority.",
                read_only=True,
            ),
        )
        corridor_controller = self.get_parameter("corridor_controller").value
        if corridor_controller not in ("ops", "mppi"):
            raise ValueError("corridor_controller must be 'ops' or 'mppi'")
        self.declare_parameter("ops_center_arcs", False, ParameterDescriptor(read_only=True))
        self.declare_parameter("ops_fast_route", False, ParameterDescriptor(read_only=True))
        self.declare_parameter("fast_executor", "f429", ParameterDescriptor(read_only=True))
        self.declare_parameter("f429_speed_scale", 0.75, ParameterDescriptor(read_only=True))
        self.declare_parameter("ops_qr_reverse_speed", 0.0, ParameterDescriptor(read_only=True))
        self.declare_parameter("ops_transport_length_m", 0.0, ParameterDescriptor(read_only=True))
        self.declare_parameter("ops_transport_width_m", 0.0, ParameterDescriptor(read_only=True))
        self.declare_parameter(
            "replan_each_leg",
            True,
            ParameterDescriptor(
                description="Plan every leg from the measured checkpoint pose.",
                read_only=True,
            ),
        )
        self.declare_parameter("require_pose_valid", True)
        self.declare_parameter("pre_scan_maneuver", False)
        self.declare_parameter("pre_scan_departure_m", 0.35)
        self.declare_parameter("pre_scan_clockwise_deg", 90.0)
        self.declare_parameter("pre_scan_settle_s", 0.4)
        self.declare_parameter("post_scan_costmap_wait_s", 0.6)
        self.declare_parameter("run_log_dir", os.path.expanduser("~/r1_run_logs"))
        self.declare_parameter("run_log_file", "")
        self.declare_parameter("record_trajectory", True)
        self.declare_parameter(
            "base_motion_service", "/r1/base/set_motion_enabled"
        )
        self.declare_parameter(
            "clear_global_costmap_service",
            "/global_costmap/clear_entirely_global_costmap",
        )
        self.declare_parameter(
            "clear_local_costmap_service",
            "/local_costmap/clear_entirely_local_costmap",
        )
        self.declare_parameter("enable_station_ops", False)
        _init_station_ops = bool(self.get_parameter("enable_station_ops").value)
        _init_align_only = False if _init_station_ops else _load_saved_align_only()
        self.declare_parameter("station_align_only", _init_align_only)
        self._active_align_only = False
        self.declare_parameter("enable_visual_align", True)
        self.declare_parameter("stacking_fallback_to_ops", False)
        self.declare_parameter("enable_ops_drift_update", True)
        self.declare_parameter("ops_update_max_xy_m", 0.15)
        self.declare_parameter("ops_update_max_yaw_deg", 12.0)
        self.declare_parameter("ops_update_correct_yaw", True)
        self.declare_parameter("station_align_config", "")
        self.declare_parameter("workcell_poses_config", "")

        self.mission: MissionDefinition = load_mission_definition(
            str(self.get_parameter("mission_file").value)
        )
        self.publish_map_to_odom = bool(
            self.get_parameter("publish_map_to_odom").value
        )
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.ops_local_origin = bool(
            self.get_parameter("ops_local_origin").value
        )
        self.ops_reset_ros_yaw_deg = float(
            self.get_parameter("ops_reset_ros_yaw_deg").value
        )

        self.callback_group = ReentrantCallbackGroup()
        self.selected_zone: int | None = None
        self.state = STATE_IDLE
        self.stage = ""
        self.current_index = 0
        self.total = 0
        self.target: Checkpoint | None = None
        self.task_code = ""
        self._task_code_event = threading.Event()
        self._cancel_event = threading.Event()
        self._mission_lock = threading.Lock()
        self._distance_remaining = math.nan
        self._planned_path: Path | None = None
        self._planned_zone: int | None = None
        self._static_map: OccupancyGrid | None = None
        self._legs = []
        self._odom_zone: int | None = None
        self._odometry: Reading | None = None
        self._ops_scale_client = None
        self._ops_boot = 0
        self._ops_synced_boot = None
        self._start_samples: tuple[Reading, ...] = ()
        self._station_samples: tuple[Reading, ...] = ()
        self._last_odom_stamp = None
        self._odom_rejection = ""
        self._odom_stats = _OdomStats()
        # Keep sequence comparison and sample publication ordered, without
        # serializing odometry behind costmap or action/service callbacks.
        self._odom_group = MutuallyExclusiveCallbackGroup()
        self._pose_valid_group = MutuallyExclusiveCallbackGroup()
        self._route_length_m = 0.0
        self._plan_message = ""
        self._pose_signal = (False, float("-inf"))
        self._selection_busy = False
        self._mission_start_pending = False
        self._latest_base_diag: dict | None = None
        self._last_diag_anomaly_key: tuple | None = None

        self.status_pub = self.create_publisher(
            MissionStatus, "/r1/mission_status", 10
        )
        self.route_pub = self.create_publisher(
            Path,
            "/r1/planned_route",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.corridor_filter_pub = self.create_publisher(
            CostmapFilterInfo, "/r1/corridor_filter_info", map_qos,
        )
        self.corridor_mask_pub = self.create_publisher(
            OccupancyGrid, "/r1/corridor_preference", map_qos,
        )
        self.create_subscription(
            OccupancyGrid, "/map", self._on_static_map, map_qos,
            callback_group=self.callback_group,
        )
        self.enable_station_ops = bool(self.get_parameter("enable_station_ops").value)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        # Competition accepts only three new camera exposures from the current
        # QR view. The independent display scanner may still hold an old code.
        self.task_sub = self.create_subscription(
            TaskCode,
            ("/r1/vision/station_qr" if self.enable_station_ops else "/r1/task_code"),
            self._on_task_code,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Bool,
            "/r1/base/pose_valid",
            self._on_base_pose_valid,
            10,  # Preserve ordered invalid transitions without serializing /odom.
            callback_group=self._pose_valid_group,
        )
        self.create_subscription(
            Odometry,
            "/odom",
            self._on_odom,
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),  # latest pose without Fast-DDS RELIABLE+depth=1 NACK stalls
            callback_group=self._odom_group,
        )
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._on_diagnostics,
            10,
            callback_group=self.callback_group,
        )
        self.select_srv = self.create_service(
            SelectStartZone,
            "/r1/select_start_zone",
            self._select_start_zone,
            callback_group=self.callback_group,
        )
        self.startup_scan_client = self.create_client(
            Trigger,
            str(self.get_parameter("startup_scan_service").value),
            callback_group=self.callback_group,
        )
        self.base_motion_client = self.create_client(
            SetMotionEnabled,
            str(self.get_parameter("base_motion_service").value),
            callback_group=self.callback_group,
        )
        self.base_parameters_client = self.create_client(
            GetParameters, "/r1_base/get_parameters", callback_group=self.callback_group
        )
        self.smoother_parameters_client = self.create_client(
            GetParameters, "/velocity_smoother/get_parameters", callback_group=self.callback_group
        )
        self.clear_scan_client = self.create_client(
            Trigger,
            "/r1/clear_startup_scan",
            callback_group=self.callback_group,
        )
        self.clear_global_client = self.create_client(
            ClearEntireCostmap,
            str(self.get_parameter("clear_global_costmap_service").value),
            callback_group=self.callback_group,
        )
        self.clear_local_client = self.create_client(
            ClearEntireCostmap,
            str(self.get_parameter("clear_local_costmap_service").value),
            callback_group=self.callback_group,
        )

        self.enable_visual_align = bool(self.get_parameter("enable_visual_align").value)
        self._ops_lock = threading.Lock()
        self._ops_corrector = OpsDriftCorrector(
            OpsUpdateConfig(
                enabled=bool(self.get_parameter("enable_ops_drift_update").value),
                max_xy_corr_m=float(self.get_parameter("ops_update_max_xy_m").value),
                max_yaw_corr_deg=float(self.get_parameter("ops_update_max_yaw_deg").value),
                correct_yaw=bool(self.get_parameter("ops_update_correct_yaw").value),
            )
        )
        align_path = str(self.get_parameter("station_align_config").value or "").strip() or DEFAULT_ALIGN_CONFIG_PATH
        poses_path = str(self.get_parameter("workcell_poses_config").value or "").strip() or DEFAULT_POSES_PATH
        # Invalid or absent station files must not prevent chassis-only runs
        # or re-calibration. Each motorised job revalidates its bound profile.
        self._station_store = StationStore(align_path)
        self.stacking_fallback_to_ops = bool(self.get_parameter("stacking_fallback_to_ops").value)
        self._station_faults = 0
        self._rough2_health = None
        self._bench_busy = False
        self._align_cfg = StationAlignConfig()
        self._poses_path = poses_path
        self._workcell_poses = WorkcellPoses()
        self._qr_ready_at = None
        self._qr_hits = 0
        self._qr_scans = 0
        self._qr_stamp_ns = 0
        self._qr_last_scan = -math.inf
        self._dock_diag_at = -math.inf
        self._station_lock = threading.Lock()
        self._vision_turntable: dict | None = None
        self._vision_pickup: dict | None = None
        self._vision_rings: dict | None = None
        self._vision_materials: list[dict] = []
        self._vision_materials_mono: float = float("-inf")
        self._vision_materials_stamp = 0
        self._previous_material_frame = None
        self._lower_arm: dict[str, dict] = {}
        self._lower_gripper: dict = {}
        self._lower_gripper_cal: dict = {}
        self._parsed_task = None

        self.task_progress_pub = self.create_publisher(TaskProgress, "/r1/task_progress", 10)
        self.ops_cal_status_pub = self.create_publisher(
            String,
            "/r1/ops_calibration_status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.vision_mode_client = self.create_client(
            SetVisionMode, "/r1/vision/set_mode", callback_group=self.callback_group
        )
        self.arm_command_client = self.create_client(
            ArmCommand, "/r1/base/arm_command", callback_group=self.callback_group
        )
        self.create_subscription(
            TurntableDetection, "/r1/vision/turntable", self._on_vision_turntable, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            PickupDetection, "/r1/vision/pickup", self._on_vision_pickup, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            RingStationDetection, "/r1/vision/rings", self._on_vision_rings, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            MaterialDetection, "/r1/vision/materials", self._on_vision_materials, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            String, "/r1/lower/arm_status", self._on_lower_arm_status, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            String, "/r1/lower/gripper_status", self._on_lower_gripper_status, 10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            String, "/r1/lower/gripper_cal_status", self._on_lower_gripper_cal_status, 10,
            callback_group=self.callback_group,
        )

        self.arm_executor = ArmWorkcellExecutor(
            self._workcell_poses,
            send_arm_cmd=self._send_arm_cmd,
            read_arm_state=self._read_arm_state,
            read_gripper_state=self._read_gripper_state,
            stop_requested=self._arm_stop_reason,
            sleep_fn=self._sleep_interruptible,
        )
        self.arm_executor.require_live_gripper = True
        self.station_ops = StationOpsRunner(
            set_vision_mode=self._set_vision_mode,
            publish_twist=self._publish_station_twist,
            read_turntable=lambda: self._read_obs("_vision_turntable"),
            read_pickup=lambda: self._read_obs("_vision_pickup"),
            read_rings=lambda: self._read_obs("_vision_rings"),
            read_materials=self._read_materials,
            arm_executor=self.arm_executor,
            report_progress=self._publish_task_progress,
            align_cfg=self._align_cfg,
            enable_visual_align=self.enable_visual_align,
            stop_reason=self._drive_stop_reason,
            sleep_fn=self._sleep_interruptible,
            log_fn=lambda msg: self.get_logger().info(f"[station_ops] {msg}"),
            session_factory=self._make_station_session,
        )
        self.drive = MissionDrive(
            self,
            self.map_frame,
            self.mission.corridors,
            self._drive_reading,
            self._drive_stop_reason,
            self._navigation_feedback,
            self.callback_group,
        )
        self.drive.profile_tracking = self.get_parameter("profile_tracking").value
        self.drive.corridor_controller = corridor_controller
        self.drive.ops_center_arcs = bool(self.get_parameter("ops_center_arcs").value)
        self.drive.ops_fast_route = bool(self.get_parameter("ops_fast_route").value)
        self.drive.f429_speed_scale = float(self.get_parameter("f429_speed_scale").value)
        self.drive.ops_qr_reverse_speed = float(self.get_parameter("ops_qr_reverse_speed").value)
        if self.drive.ops_fast_route and not self.drive.centered_stage("RAW_PICK_1"):
            raise ValueError("Fast route requires OPS and measured centered arcs")
        backend = self.get_parameter("fast_executor").value
        if backend not in ("f429", "rk"):
            raise ValueError("fast_executor must be f429 or rk")
        f429_segments = self.drive.ops_fast_route and backend == "f429"
        if f429_segments or self.get_parameter("enable_motion_on_start").value:
            from r1_interfaces.srv import MotorDebug
            self._ops_request_type = lambda: MotorDebug.Request()
            self._ops_scale_client = self.create_client(
                MotorDebug, "/r1/base/motor_debug", callback_group=self.callback_group)
        if f429_segments:
            from .segment_client import SegmentClient
            self.drive.segment_client = SegmentClient(
                self, self._segment_transform, self.callback_group)
        self.drive.ops_transport_size = tuple(
            float(self.get_parameter(name).value)
            for name in ("ops_transport_length_m", "ops_transport_width_m")
        )
        self.recorder = RunRecorder(
            log_dir=str(self.get_parameter("run_log_dir").value),
            log_file=str(self.get_parameter("run_log_file").value),
            record_trajectory=bool(self.get_parameter("record_trajectory").value),
        )
        self.mission_server = ActionServer(
            self,
            RunMission,
            "/r1/run_mission",
            execute_callback=self._execute_with_bus,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self.callback_group,
        )

        self.tf_broadcaster = TransformBroadcaster(self)
        self._bench = StationBench(self)
        if self.drive.ops_fast_route and backend == "f429":
            from rcl_interfaces.srv import SetParametersAtomically
            from .field_layout import bind_mission, load_layout
            from .field_planning import SERVICE, field_request
            self.drive.layout = load_layout()
            self.mission = bind_mission(self.mission, self.drive.layout)
            self._field_service = self.create_service(
                SetParametersAtomically, SERVICE, lambda req, res: field_request(self, req, res),
                callback_group=self.callback_group)
        self.create_timer(
            0.05,
            self._publish_map_to_odom,
            callback_group=self.callback_group,
        )
        self.create_timer(
            0.5,
            self._publish_status,
            callback_group=self.callback_group,
        )
        self._publish_status()
        tracker = self.drive.controller_mode
        self.get_logger().info(
            f"loaded mission with {len(self.mission.checkpoints)} checkpoints; tracker: {tracker}"
        )

    def _on_goal(self, goal_request):
        with self._mission_lock:
            if (
                getattr(self, "_bench_busy", False)
                or self._selection_busy
                or self._mission_start_pending
                or self.state in {STATE_RUNNING, STATE_WAITING_QR}
            ):
                return GoalResponse.REJECT
            if goal_request.start_zone not in self.mission.start_zones:
                return GoalResponse.REJECT
            if self._execution_pose_blocker():
                self.get_logger().warn("rejecting mission: OPS pose is not ready")
                return GoalResponse.REJECT
            self._cancel_event.clear()
            self._mission_start_pending = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle):
        self._cancel_event.set()
        return CancelResponse.ACCEPT

    def _on_static_map(self, message: OccupancyGrid) -> None:
        info = message.info
        if message.header.frame_id == self.map_frame and (
            abs(info.resolution - LATTICE_RESOLUTION) <= 1e-6
        ):
            mask = OccupancyGrid(header=message.header, info=info)
            mask.data = list(self.mission.corridors.preference_mask(
                info.width, info.height, info.resolution,
                info.origin.position.x, info.origin.position.y,
            ))
            self.corridor_mask_pub.publish(mask)
            self.corridor_filter_pub.publish(CostmapFilterInfo(
                header=message.header,
                type=0,
                filter_mask_topic="/r1/corridor_preference",
                base=0.0,
                multiplier=1.0,
            ))
        self._static_map = message

    def _select_start_zone(
        self, request: SelectStartZone.Request, response: SelectStartZone.Response
    ):
        with self._mission_lock:
            if self._selection_busy or getattr(self, "_bench_busy", False):
                response.success = False
                response.zone = self.selected_zone or 0
                response.message = "route planning is already in progress"
                return response
            if self._mission_start_pending or self.state in {
                STATE_RUNNING, STATE_WAITING_QR
            }:
                response.success = False
                response.zone = self.selected_zone or 0
                response.message = "mission is running"
                return response
            if request.zone not in self.mission.start_zones:
                response.success = False
                response.zone = request.zone
                response.message = "unknown start zone"
                return response
            self.selected_zone = int(request.zone)
            self.state = STATE_SELECTED
            self.stage = "READY"
            self.current_index = 0
            self.target = None
            self._distance_remaining = math.nan
            self.total = len(self.mission.checkpoint_sequence(request.zone))
            self._planned_path = None
            self._planned_zone = None
            self._route_length_m = 0.0
            self._plan_message = ""
            self._selection_busy = True
            self._cancel_event.clear()

        try:
            try:
                if self._static_map is None:
                    raise DriveError("等待静态地图")
                alpha = refresh_geometry(self).ops_mount_yaw_deg
                field = self.drive.nominal_field(self._static_map)
                start = map_pose(ops_start(self.mission.start_zones[self.selected_zone], alpha))
                sequence = ops_sequence(self.mission.checkpoint_sequence(self.selected_zone), alpha)
                self._store_route(self._plan_route(field, start, sequence))
                self.stage = "PLANNED"
            except (DriveError, ValueError) as exc:
                self._plan_message = str(exc)
                self.stage = "PLAN_ERROR"
                self.state = STATE_ERROR

            with self._mission_lock:
                response.success = self._planned_path is not None
                response.zone = request.zone
                response.message = (
                    self._plan_message or "start zone selected"
                )
            self._publish_status()
            return response
        finally:
            with self._mission_lock:
                self._selection_busy = False

    def _on_task_code(self, message: TaskCode) -> None:
        if self.enable_station_ops:
            now = time.monotonic()
            start = self._qr_ready_at
            sent = now
            # A repeated camera stamp or a heartbeat without a new exposure
            # cannot prolong the capture window.
            if hasattr(message, "header"):
                frame = frame_time(self, message)
                if (frame["stamp_ns"] <= self._qr_stamp_ns
                        or not math.isfinite(frame["captured"])):
                    return
                sent = frame["captured"]
                self._qr_stamp_ns = frame["stamp_ns"]
                advanced = message.scans > self._qr_scans
                self._qr_scans = message.scans
                if advanced:
                    self._qr_last_scan = sent
                if not advanced:
                    self._qr_hits = message.hits
                    return
            previous = self._qr_hits
            self._qr_hits = message.hits
            if (start is None or not message.confirmed or message.latched
                    or message.hits <= previous or not 0 <= message.age_s <= sent-start
                    or now-sent+message.age_s >= .60):
                return
            try:
                parse_task_code(message.text)
            except ValueError:
                return
            self._qr_ready_at = None
        if message.text:
            self.task_code = message.text
            self._task_code_event.set()
            self._publish_status()

    def _on_odom(self, message: Odometry) -> None:
        now = time.monotonic()
        stats = getattr(self, "_odom_stats", None)
        stamp = getattr(message.header, "stamp", None)
        key = (stamp.sec, stamp.nanosec) if stamp is not None else None
        rejection = ""
        if message.header.frame_id != self.odom_frame or message.child_frame_id != self.base_frame:
            rejection = (f"frame_id={message.header.frame_id!r}, "
                         f"child_frame_id={message.child_frame_id!r}")
        elif key is not None and self._last_odom_stamp is not None and key <= self._last_odom_stamp:
            rejection = "duplicate stamp" if key == self._last_odom_stamp else "out-of-order stamp"
        else:
            p = message.pose.pose.position
            velocities = message.twist.twist
            pose = Pose(p.x, p.y, yaw(message.pose.pose.orientation))
            speed = (velocities.linear.x, velocities.linear.y, velocities.angular.z)
            if not all(math.isfinite(value) for value in (*pose, *speed)):
                rejection = "non-finite /odom"
        self._odom_rejection = rejection
        if stats is not None:
            stats.record(now, self.stage, rejection)
        if rejection:
            return
        if key is not None:
            self._last_odom_stamp = key
        sample = Reading(pose, speed, now)
        self._odometry = sample
        if getattr(self, "_ops_scale_client", None) is not None and not self.drive._motion_stopped(sample):
            self._ops_unsettled_at = now
        self._station_samples = (*getattr(self, "_station_samples", ())[-15:], sample)
        # /odom is the only callback appending these immutable tuples. Reading
        # the current tuple does not require waiting on the map transform lock.
        if self.stage == "STARTING" and self.ops_local_origin and self.drive.ops_fast_route:
            if self.drive._motion_stopped(sample) and not self._execution_pose_blocker():
                self._start_samples = (*self._start_samples[-23:], sample)
            else:
                self._start_samples = ()

    def _align_start_heading(self, snapshot):
        """Apply a single rigid map-to-odom rotation for this run only."""
        with self._ops_lock:
            samples = self._start_samples
            bias = start_yaw_bias_deg(samples, self.ops_reset_ros_yaw_deg, time.monotonic())
            if bias is not None:
                start = self.mission.start_zones[self.selected_zone]
                if alpha := getattr(self.drive, "ops_mount_yaw_deg", 0.):
                    start = ops_start(start, alpha)
                self._ops_corrector.reset_to_start_zone(start, self.ops_reset_ros_yaw_deg + bias)
            snapshot["start_heading"] = {
                "sample_count": len(samples),
                "bias_deg": bias,
                "ops_mount_yaw_deg": getattr(self.drive, "ops_mount_yaw_deg", 0.),
                "map_to_odom": self._ops_corrector.transform.as_dict(),
            }
        if getattr(self, "_odom_stats", None) is not None:
            snapshot["start_heading"].update(self._odom_stats.snapshot())
        self.recorder.set_config_snapshot(snapshot)
        if bias is not None:
            self._publish_map_to_odom()
            self._publish_ops_calibration_status()
            self.get_logger().info(f"OPS stationary start yaw bias {bias:+.3f} deg")

    def _drive_reading(self, *, station=False) -> Reading | None:
        # StationMotion checks age itself, with the original receipt stamp.
        # Do not collapse an old stationary sample into an unexplained None.
        sample = self._odometry
        if (
            sample is None
            or (not station and time.monotonic() - sample.stamp > (
                .25 if getattr(getattr(self,"drive",None),"segment_client",None) else .20))
            or self._execution_pose_blocker()
        ):
            return None
        with self._ops_lock:
            initialized = self._ops_corrector.initialized
            tf = self._ops_corrector.transform
        if self.ops_local_origin:
            if not initialized:
                return None
            return Reading(tf.apply(sample.pose), sample.velocity, sample.stamp)
        if initialized:
            return Reading(tf.apply(sample.pose), sample.velocity, sample.stamp)
        return sample

    def _segment_transform(self):
        with self._ops_lock:
            if not self._ops_corrector.initialized:
                raise ValueError("OPS 地图变换尚未初始化")
            return self._ops_corrector.transform

    def _drive_stop_reason(self) -> str:
        if (getattr(self, "_ops_synced_boot", None) is not None
                and self._ops_synced_boot != self._ops_boot):
            return "下位机重启，OPS 倍率与原点失效，请重新发车"
        return "mission canceled" if self._cancel_event.is_set() else self._execution_pose_blocker()

    def _on_base_pose_valid(self, message: Bool) -> None:
        if not message.data:
            self._station_faults = getattr(self, "_station_faults", 0) + 1
        self._pose_signal = (bool(message.data), time.monotonic())

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for st in message.status:
            kv = {item.key: item.value for item in st.values}
            # Before the first status (or after a serial disconnect), r1_base
            # may have no wheel or motor keys. Do not keep the last good frame.
            if (getattr(st, "name", "") != "r1_base" and
                    not any(k in kv for k in ("wheel_rpm", "safety_flags", "motor_ready"))):
                continue
            level = st.level[0] if isinstance(st.level, (bytes, bytearray)) and st.level else int(st.level or 0)
            diag = {
                "message": str(st.message),
                "flags": kv.get("flags"),
                "level": level,
                "motor_ready": kv.get("motor_ready"),
                "link_alive": kv.get("link_alive"),
                "serial_connected": kv.get("serial_connected"),
                "motion_ready": kv.get("motion_ready"),
                "emergency_stop": kv.get("emergency_stop"),
                "safety_flags": kv.get("safety_flags"),
                "ops_flags": kv.get("ops_flags"),
                "protocol_crc_errors": kv.get("protocol_crc_errors"),
                "tx_errors": kv.get("tx_errors"),
                "lower_bad_frames": kv.get("lower_bad_frames"),
                "lower_rx_overruns": kv.get("lower_rx_overruns"),
                "actual_valid_mask": kv.get("actual_valid_mask"),
                "pose_valid": kv.get("pose_valid"),
                "ops_sequence": kv.get("ops_sequence"),
                "ops_derivative_dt_s": kv.get("ops_derivative_dt_s"),
                "ops_last_burst": kv.get("ops_last_burst"),
                "motion_blocker": kv.get("motion_blocker"),
            }
            diag["actual_rpm_x10"] = kv.get("actual_rpm_x10", "")
            diag["status_age_s"] = kv.get("status_age_s")
            diag["wheel_rpm"] = kv.get("wheel_rpm", "")
            diag["lower_uptime_ms"] = kv.get("lower_uptime_ms")
            previous = getattr(self, "_latest_base_diag", None) or {}
            stamp = time.monotonic()
            try:
                uptime = int(diag["lower_uptime_ms"])
                diag["restart"] = uptime < 0 or uptime < int(previous.get("lower_uptime_ms", 0))
            except (TypeError, ValueError):
                diag["restart"] = True  # No reliable continuity across these samples.
            if diag["restart"] or diag["serial_connected"] != "True":
                self._ops_boot = getattr(self, "_ops_boot", 0) + 1
            if (getattr(self, "stage", "") == "SYNC_OPS" and
                    (stop_problem(diag, 0.) or diag.get("pose_valid") != "True"
                     or diag.get("motion_blocker"))):
                self._ops_unsettled_at = stamp
            diag["diagnostic_gap"] = bool(
                previous and not 0 <= stamp - getattr(self, "_dock_diag_at", stamp) <= .60)
            diag["station_problem"] = station_diag_problem(diag)
            is_anomaly = bool(diag["station_problem"])
            if is_anomaly:
                self._station_faults = getattr(self, "_station_faults", 0) + 1
            self._latest_base_diag = diag
            self._dock_diag_at = stamp
            # A diagnostic sample is asynchronous and may cover only some
            # motors. Preserve the validity mask and its own timestamp.
            if 'actual_rpm_x10' in kv and hasattr(self, 'drive'):
                try:
                    actual = tuple(map(int, kv['actual_rpm_x10'].split(',')))
                    applied = tuple(map(int, kv['wheel_rpm'].split(',')))
                    mask = int(kv['actual_valid_mask'], 0)
                    age = float(kv['status_age_s'])
                    if len(actual) == len(applied) == 4 and 0. <= age < math.inf:
                        self.drive.wheel_feedback = (time.monotonic() - age, dict(
                            actual_rpm_x10=actual, wheel_rpm=applied, actual_valid_mask=mask,
                        # Latest /diagnostics snapshot, not the per-pose OPS9 sequence.
                        diag_ops_sequence=kv.get("ops_sequence"),
                        diag_ops_derivative_dt_s=kv.get("ops_derivative_dt_s"),
                        diag_ops_last_burst=kv.get("ops_last_burst")))
                except (KeyError, ValueError):
                    self.drive.wheel_feedback = None
            anomaly_key = (
                diag["station_problem"],
                diag["message"],
                diag["emergency_stop"],
                diag["safety_flags"],
                diag["motor_ready"],
            )
            if self.recorder.active and is_anomaly and anomaly_key != self._last_diag_anomaly_key:
                self._last_diag_anomaly_key = anomaly_key
                self.recorder.record_diag_event(diag)
            elif not is_anomaly:
                self._last_diag_anomaly_key = None

    def _query_runtime_parameters(self, client, names, label) -> dict:
        future = None
        try:
            if not client.wait_for_service(timeout_sec=0.2):
                raise RuntimeError(f"{label} parameter service unavailable")
            request = GetParameters.Request()
            request.names = list(names)
            future = client.call_async(request)
            if not self._wait_future(future, 0.3):
                raise RuntimeError(f"{label} parameter query timed out or canceled")
            response = future.result()
            if response is None or len(response.values) != len(request.names):
                raise RuntimeError(f"{label} parameter response has an unexpected length")
            values = {
                name: parameter_value_to_python(value)
                for name, value in zip(request.names, response.values)
            }
            if any(value is None for value in values.values()):
                raise RuntimeError(f"{label} parameter response contains unset values")
            return values
        finally:
            if future is not None and not future.done():
                future.cancel()

    def _build_config_snapshot(self) -> dict:
        mission_file = str(self.get_parameter("mission_file").value)
        nav2_file = ""
        base_file = ""
        try:
            nav2_file = os.path.join(
                get_package_share_directory("r1_navigation"), "config", "nav2.yaml"
            )
        except Exception:
            pass
        try:
            base_file = os.path.join(
                get_package_share_directory("r1_base"), "config", "r1_base.yaml"
            )
        except Exception:
            pass
        snapshot = load_config_snapshot(
            mission_file=mission_file,
            nav2_file=nav2_file,
            base_file=base_file,
        )
        snapshot["mission_node"] = {
            name: parameter.value
            for name, parameter in self.get_parameters_by_prefix("").items()
        }
        snapshot["controller_mode"] = self.drive.controller_mode
        snapshot["ops_controller"] = settings_snapshot()
        snapshot["r1_base_source"] = "config_file"
        try:
            snapshot["r1_base"] = self._query_runtime_parameters(
                self.base_parameters_client, BASE_CONTROL_PARAMETERS, "r1_base"
            )
            snapshot["r1_base_source"] = "runtime"
        except Exception as exc:
            snapshot["r1_base_query_error"] = str(exc)
        if getattr(self.drive, "segment_client", None) is not None:
            # The F429 owns motion. Avoid a service timeout on an inactive node.
            snapshot["velocity_smoother_source"] = "inactive_f429"
            return snapshot
        snapshot["velocity_smoother_source"] = "config_file"
        try:
            values = self._query_runtime_parameters(
                self.smoother_parameters_client, SMOOTHER_CONTROL_PARAMETERS, "velocity_smoother"
            )
            snapshot.setdefault("nav2", {})["velocity_smoother"] = values
            snapshot["velocity_smoother_source"] = "runtime"
        except Exception as exc:
            snapshot["velocity_smoother_query_error"] = str(exc)
        return snapshot

    def _execution_pose_blocker(self) -> str:
        valid, received_at = self._pose_signal
        if bool(self.get_parameter("require_pose_valid").value) and (
            not valid or time.monotonic() - received_at > POSE_SIGNAL_MAX_AGE_S
        ):
            return "OPS 定位未就绪，不能启动实车"
        return ""

    def _wait_future(
        self, future, timeout_s: float, *, cancelable: bool = True
    ) -> bool:
        deadline = time.monotonic() + timeout_s
        # The arm and camera services return on another executor worker.
        # Wake on the real completion instead of charging a 20 ms sleep to
        # every short RPC. Leave the cancellable navigation path unchanged.
        wake = None
        if not cancelable and callable(getattr(future, "add_done_callback", None)):
            wake = threading.Event()
            future.add_done_callback(lambda _: wake.set())
        while rclpy.ok() and not future.done():
            if cancelable and self._cancel_event.is_set():
                return False
            if time.monotonic() >= deadline:
                return False
            if wake is None:
                time.sleep(0.02)
            else:
                wake.wait(min(.02, max(0., deadline-time.monotonic())))
        return future.done()

    def _trigger(self, client, timeout, label):
        if not client.wait_for_service(timeout_sec=1.5):
            raise DriveError(f"{label} service unavailable")
        future = client.call_async(Trigger.Request())
        if not self._wait_future(future, timeout):
            raise DriveError(f"{label} did not complete")
        response = future.result()
        if not response.success:
            raise DriveError(f"{label}: {response.message}")

    def _wait_task_code(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            if self._cancel_event.is_set():
                return False
            if self._task_code_event.wait(0.1):
                self._task_code_event.clear()
                return bool(self.task_code)
        return False

    def _publish_status(self) -> None:
        message = MissionStatus()
        message.stamp = self.get_clock().now().to_msg()
        message.state_code = self.state
        message.state = STATE_NAMES.get(self.state, "UNKNOWN")
        message.start_zone = self.selected_zone or 0
        message.current_index = self.current_index
        message.total_checkpoints = self.total
        message.stage = self.stage
        message.task_code = self.task_code
        message.progress = (
            float(self.current_index) / float(self.total)
            if self.total
            else 0.0
        )
        message.route_length_m = self._route_length_m
        message.remaining_distance_m = (
            self._distance_remaining
            if math.isfinite(self._distance_remaining)
            else -1.0
        )
        message.route_ready = (
            self.selected_zone is not None
            and self._planned_path is not None
            and self.selected_zone == self._planned_zone
        )
        message.running = self.state in {STATE_RUNNING, STATE_WAITING_QR}
        message.completed = self.state == STATE_COMPLETED
        message.error_code = 1 if self.state == STATE_ERROR else 0
        message.message = self._plan_message or self.stage
        if self.target is not None:
            message.target_pose.header.stamp = message.stamp
            message.target_pose.header.frame_id = self.mission.frame_id
            message.target_pose.pose.position.x = self.target.x
            message.target_pose.pose.position.y = self.target.y
            angle = math.radians(self.target.yaw_deg)
            message.target_pose.pose.orientation.z = math.sin(angle / 2)
            message.target_pose.pose.orientation.w = math.cos(angle / 2)
        self.status_pub.publish(message)

    def _publish_map_to_odom(self) -> None:
        if not self.publish_map_to_odom:
            return
        with self._ops_lock:
            tf = self._ops_corrector.transform if self._ops_corrector.initialized else None
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        if tf is None:
            transform.transform.translation.x = 0.0
            transform.transform.translation.y = 0.0
            transform.transform.rotation.z = 0.0
            transform.transform.rotation.w = 1.0
        else:
            transform.transform.translation.x = tf.tx
            transform.transform.translation.y = tf.ty
            transform.transform.rotation.z = math.sin(tf.dyaw / 2.0)
            transform.transform.rotation.w = math.cos(tf.dyaw / 2.0)
        self.tf_broadcaster.sendTransform(transform)

    def _publish_ops_calibration_status(self) -> None:
        with self._ops_lock:
            summary = self._ops_corrector.summary()
            last = getattr(self, "_last_absolute_ops", None)
            history = self._ops_corrector.history
            if last is not None and history and last is history[-1]:
                from .ops_calibration import pose_mm
                summary["last_update"]["true_pose"] = pose_mm(last.target_map_pose)
        self.ops_cal_status_pub.publish(String(data=json.dumps(summary, ensure_ascii=False)))

    def _plan_route(self, field, start, sequence, *, recover_start=False, executing=False):
        legs = []
        zone = self.mission.start_zones.get(self.selected_zone)
        origin = (map_pose(ops_start(zone, getattr(field, "ops_mount_yaw_deg", 0.)))
                  if zone is not None else None)
        at_origin = (
            origin is not None and math.hypot(start.x - origin.x, start.y - origin.y) <= 1e-5
            and abs(wrap(start.yaw - origin.yaw)) <= 1e-5
        )
        for checkpoint in sequence:
            if executing and (reason := self._drive_stop_reason()):
                raise DriveError(reason)
            goal = map_pose(checkpoint)
            try:
                leg = self.drive.plan_leg(
                    field, start, goal, recover=recover_start and not legs,
                    round_start=at_origin and not legs and checkpoint.stage == "QR_SCAN",
                    stage=checkpoint.stage,
                )
            except DriveError as exc:
                raise DriveError(f"{checkpoint.name}：{exc}") from exc
            legs.append(leg)
            start = goal
        return legs

    def _store_route(self, legs, *, after_scan=False, from_index=0):
        # A recovery starts at the stopped pose, which may be past the end
        # of the last completed leg. Publish only the remaining plan then.
        poses = [pose for leg in legs[from_index:] for pose in leg.poses()]
        points = [pose for i, pose in enumerate(poses) if i == 0 or pose != poses[i - 1]]
        self._legs = legs
        self._planned_path = self.drive.path_message(points)
        self._planned_zone = self.selected_zone
        self._route_length_m = sum(distance(a, b) for a, b in pairwise(points))
        label = "开局扫描后 Lattice 路线" if after_scan else "Lattice 通道路线"
        if getattr(self.drive, "layout", None) is not None:
            label = "F429 动态路线"
        self._plan_message = f"{label}：{self._route_length_m:.2f} m"
        if hasattr(self, "recorder"):
            # The UI shows the remaining route. The run report keeps the full
            # route, including completed legs, when a later leg is replanned.
            full_poses = [pose for leg in legs for pose in leg.poses()]
            full_length_m = sum(distance(a, b) for a, b in pairwise(full_poses))
            self.recorder.set_planned_route_length(full_length_m)
        self.route_pub.publish(self._planned_path)
        self._publish_status()

    def _navigation_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        distance = getattr(feedback, "distance_remaining", None)
        if distance is None:
            distance = getattr(feedback, "distance_to_goal", 0.0)
        self._distance_remaining = float(distance)

    def _sleep_interruptible(self, seconds: float) -> None:
        self._cancel_event.wait(max(0.0, float(seconds)))

    def _read_obs(self, attr: str) -> dict | None:
        with self._station_lock:
            val = getattr(self, attr, None)
            return dict(val) if val is not None else None

    def _read_arm_state(self) -> dict:
        with self._station_lock:
            return {k: dict(v) for k, v in self._lower_arm.items()}

    def _read_gripper_state(self) -> tuple[dict, dict]:
        with self._station_lock:
            return dict(self._lower_gripper), dict(self._lower_gripper_cal)

    def _on_vision_turntable(self, msg: TurntableDetection) -> None:
        with self._station_lock:
            self._vision_turntable = {
                **frame_time(self, msg), "layer": "turntable",
                "detail": str(getattr(msg, "detail", "") or ""),
                "centres": ((float(msg.center_x_px), float(msg.center_y_px)),),
                "detected": bool(msg.detected),
                "stable": bool(msg.stable),
                "center_x_px": float(msg.center_x_px),
                "center_y_px": float(msg.center_y_px),
                "radius_px": float(msg.radius_px),
                "stamp_mono": time.monotonic(),
            }

    def _on_vision_pickup(self, msg: PickupDetection) -> None:
        with self._station_lock:
            self._vision_pickup = {
                **frame_time(self, msg),
                "detected": bool(msg.detected),
                "ready": bool(msg.ready),
                "calibrated": bool(msg.calibrated),
                "motion_confirmed": bool(msg.motion_confirmed),
                "slot_colors": tuple(int(v) for v in msg.slot_colors),
                "max_speed_px_s": float(msg.max_speed_px_s),
                "stamp_mono": time.monotonic(),
            }

    def _on_vision_rings(self, msg: RingStationDetection) -> None:
        with self._station_lock:
            self._vision_rings = {
                **frame_time(self, msg),
                "layer": "stacking" if msg.scope.startswith("stacked") else "rings",
                "partial": msg.scope == "partial",
                "detail": str(getattr(msg, "detail", "") or ""),
                "centres": tuple((float(r.center_x), float(r.center_y)) for r in msg.rings),
                "detected": bool(msg.detected),
                "stable": bool(msg.stable),
                "calibrated": bool(msg.calibrated),
                "error_x_mm": float(msg.error_x_mm),
                "error_y_mm": float(msg.error_y_mm),
                "angle_error_deg": float(msg.angle_error_deg),
                "position_error_mm": float(msg.position_error_mm),
                "stamp_mono": time.monotonic(),
            }

    def _on_vision_materials(self, msg: MaterialDetection) -> None:
        frame = frame_time(self, msg)
        items = [
            {
                **frame,
                "color_id": int(m.color_id),
                "color_name": str(m.color_name),
                "center_x": float(m.center_x),
                "center_y": float(m.center_y),
                "area_px": float(m.area_px),
                "stable": bool(m.stable),
            }
            for m in msg.materials
        ]
        with self._station_lock:
            if (not math.isfinite(frame["captured"]) or
                    frame["stamp_ns"] <= self._vision_materials_stamp):
                return
            self._previous_material_frame = None
            if self._vision_materials_stamp and math.isfinite(self._vision_materials_mono):
                self._previous_material_frame = MaterialFrame(
                    self._vision_materials, self._vision_materials_mono, self._vision_materials_stamp)
            valid = valid_material_report(msg)
            self._vision_materials = items if valid else []
            self._vision_materials_mono = frame["captured"] if valid else -math.inf
            self._vision_materials_stamp = frame["stamp_ns"]

    def _read_materials(self) -> list[dict]:
        with self._station_lock:
            if (time.monotonic() - self._vision_materials_mono) >= .60:
                return []
            return MaterialFrame((dict(item) for item in self._vision_materials),
                                 self._vision_materials_mono, self._vision_materials_stamp,
                                 previous=self._previous_material_frame)

    def _on_lower_arm_status(self, msg: String) -> None:
        try:
            raw = bytes.fromhex(str(msg.data).strip())
        except ValueError:
            return
        if len(raw) < 28:
            return
        state, fault, flags, axis, pos_cmm, target_cmm, _, _, bus_flags = struct.unpack_from("<BBBBiiiBB", raw, 0)
        state_names = {0: "INIT", 1: "HOMING", 2: "READY", 3: "MOVING", 4: "FAULT", 5: "OFFLINE", 6: "JOG", 7: "TRAVEL", 8: "VEL"}
        with self._station_lock:
            self._lower_arm[str(axis)] = {
                "axis": axis,
                "state": state,
                "state_name": state_names.get(state, f"STATE_{state}"),
                "fault": fault,
                **arm_motor_detail(raw),
                "homed": bool(flags & 0x01),
                "motor_ok": bool(flags & 0x10),
                "home_active": bool(flags & 0x08),
                "limit_sw": bool(flags & 0x80),
                "moving": bool(flags & 0x02),
                "arrived": bool(flags & 0x04),
                "bus_faulted": bool(bus_flags & 0x01),
                "motion_blocked": bool(bus_flags & 0x02),
                "max_limit": (struct.unpack_from("<H", raw, 30)[0] / 10. or None)
                             if len(raw) >= 33 else None,
                "pos": round(pos_cmm / 100.0, 2),
                "target": round(target_cmm / 100.0, 2),
                "rx_mono": time.monotonic(),
            }

    def _on_lower_gripper_status(self, msg: String) -> None:
        try:
            raw = bytes.fromhex(str(msg.data).strip())
        except ValueError:
            return
        if len(raw) < 28:
            return
        pos, err, flags = struct.unpack_from("<HBB", raw, 0)
        moving = raw[27]
        with self._station_lock:
            self._lower_gripper = {
                "pos": int(pos),
                "speed": struct.unpack_from("<H", raw, 18)[0],
                "age_ms": struct.unpack_from("<H", raw, 4)[0],
                "cal_active": bool(flags & 4),
                "valid": bool(flags & 2),
                "err_status": int(raw[26]),
                "err": int(err),
                "online": bool(flags & 0x01),
                "moving": bool(moving),
                "rx_mono": time.monotonic(),
            }

    def _on_lower_gripper_cal_status(self, msg: String) -> None:
        try:
            raw = bytes.fromhex(str(msg.data).strip())
        except ValueError:
            return
        if len(raw) < 16:
            return
        flags, mask, _res, _err, _cur, closed_raw, center_raw, open_raw = struct.unpack_from(
            "<BBBBHHHH", raw, 0
        )
        with self._station_lock:
            self._lower_gripper_cal = {
                "active": bool(flags & 0x01),
                "valid": bool(flags & 0x02),
                "captured_mask": int(mask),
                "closed_raw": int(closed_raw) if (mask & 0x01) else None,
                "center_raw": int(center_raw) if (mask & 0x02) else None,
                "open_raw": int(open_raw) if (mask & 0x04) else None,
                "rx_mono": time.monotonic(),
            }

    def _set_vision_mode(self, mode: str, reset_history: bool = True) -> tuple[bool, str]:
        if not self.vision_mode_client.wait_for_service(timeout_sec=2.0):
            return False, "r1_vision set_mode service is unavailable"
        req = SetVisionMode.Request()
        req.mode = str(mode)
        req.reset_history = bool(reset_history)
        future = self.vision_mode_client.call_async(req)
        if not self._wait_future(future, 3.0, cancelable=False):
            return False, "r1_vision set_mode service timed out"
        resp = future.result()
        if resp is None:
            return False, "r1_vision set_mode returned no response"
        return bool(resp.success), str(resp.message)

    def _arm_stop_reason(self):
        if getattr(self, "_bench_busy", False):
            if reason := self._bench.stop_reason():
                return reason
        if reason := self._drive_stop_reason():
            return reason
        if getattr(getattr(self.drive, "segment_client", None), "_token", 0):
            return "F429 底盘运动段尚未释放"
        return ""

    def _wait_arm_window(self):
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if reason := self._arm_stop_reason():
                raise DriveError(reason)
            sample = self._drive_reading()
            now = time.monotonic()
            if (sample and now - sample.stamp <= .20 and
                    chassis_quiet(self._latest_base_diag or {}, now - self._dock_diag_at, sample.velocity)):
                return
            self._sleep_interruptible(.02)
        raise DriveError("等待机械臂操作前的底盘停稳反馈超时")

    def _prepare_workcell(self, *, require_tray=False):
        self._wait_arm_window()
        if getattr(self, "_active_align_only", False):
            poses = self._workcell_poses
            safe = poses.limits["z"]["safe"]
            if not all(p.z >= safe for p in (poses.travel, poses.turntable_view, poses.place_view)):
                raise DriveError("纯纠偏的跑图位和两套观测位均不得低于安全旋转高度")
        else:
            self._workcell_poses = load_workcell_poses(
                self._poses_path, require_saved=True, live=self._read_arm_state())
        if require_tray or getattr(self, "enable_station_ops", False):
            self._workcell_poses.tray_turntable.require(self._workcell_poses.limits)
        self.arm_executor.poses = self._workcell_poses
        self.arm_executor._sent.clear()
        self.arm_executor._held_xr = self.arm_executor._staged_tray = None
        self.arm_executor.move_to_travel()

    def _on_set_parameters(self, params):
        align_val = None
        for param in params:
            if param.name == "station_align_only":
                if type(param.value) is not bool:
                    return SetParametersResult(
                        successful=False, reason="station_align_only 必须是布尔值"
                    )
                if param.value and getattr(self, "enable_station_ops", False):
                    return SetParametersResult(
                        successful=False, reason="比赛档 stations-* 禁止启用纯纠偏开关"
                    )
                align_val = param.value
        if align_val is not None and not getattr(self, "enable_station_ops", False):
            try:
                _save_align_only(align_val)
            except Exception as exc:
                self.get_logger().error(f"failed to persist station_align_only: {exc}")
                return SetParametersResult(
                    successful=False, reason=f"任务参数保存失败: {exc}"
                )
        return SetParametersResult(successful=True)

    def _prepare_plain_travel(self) -> None:
        """Ensure a live arm moves to saved travel pose before plain map-* driving."""
        try:
            raw = read_doc(self._poses_path)
        except Exception as exc:
            self.get_logger().warn(f"纯跑图跳过跑图位归位: 无法读取位姿文件 ({exc})")
            return
        travel_raw = raw.get("travel")
        # X/R must be taught. A missing Z is resolved by travel_pose_only.
        if not isinstance(travel_raw, dict) or not all(k in travel_raw for k in "xr"):
            return
        live = self._read_arm_state()
        now = time.monotonic()
        if not _arm_axes_online(live, now):
            self.get_logger().info("纯跑图: 未检测到在线机械臂，跳过跑图位归位")
            return
        # Online arm must be homed and healthy so the robot never drives outside travel pose.
        arm_feedback(live, now)
        poses = travel_pose_only(self._poses_path, live)
        if poses.travel.z < poses.limits["z"]["safe"]:
            raise DriveError("跑图位低于安全旋转高度")
        self._wait_arm_window()
        self._workcell_poses = poses
        self.arm_executor.poses = poses
        self.arm_executor._sent.clear()
        self.arm_executor._held_xr = self.arm_executor._staged_tray = None
        self.arm_executor.move_to_travel()

    def _make_station_session(self, stage):
        if self.target is None or self.target.stage != stage:
            raise DriveError(f"{stage} 工位与当前任务不一致")
        return make_session(self, self.target)

    def _begin_qr_view(self):
        self._wait_arm_window()
        self.arm_executor.move_to_qr_view()
        self._reset_qr_capture()

    def _reset_qr_capture(self):
        self.task_code = ""
        self._task_code_event.clear()
        self._qr_last_scan = -math.inf
        self._qr_hits = self._qr_scans = self._qr_stamp_ns = 0
        self._qr_ready_at = time.monotonic()

    def _read_confirmed_qr(self):
        if self._task_code_event.is_set():
            return self.task_code
        start = self._qr_ready_at
        if start is not None and time.monotonic()-max(start, self._qr_last_scan) >= .60:
            raise DriveError("扫码相机连续 0.6 s 无新增解码帧，已停止搜索")
        return ""

    def _send_arm_cmd(self, op: int, axis: int, target_cmm: int = 0, speed: int = 0, accel: int = 0) -> tuple[bool, str]:
        if getattr(self, "_active_align_only", False) and op != 3:
            poses = self._workcell_poses
            is_open_cmd = (
                (op == 20 and axis == 2)
                or (op == 9 and axis == 0 and target_cmm == int(poses.fallback_open_pos))
            )
            if not is_open_cmd:
                if op != 2 or axis not in (0, 1, 2):
                    raise DriveError("纯纠偏禁止抓放、夹爪闭合和托盘指令")
                if axis == 0:
                    allowed_z = {round(poses.travel.z * 100), round(poses.turntable_view.z * 100),
                                 round(poses.place_view.z * 100), round(ring_park_height(poses) * 100)}
                    stack_z = getattr(poses.place_view, "stack_z", None)
                    if stack_z is not None:
                        allowed_z.add(round(stack_z * 100))
                    min_safe = math.ceil(poses.limits["z"]["safe"] * 100 - 1e-8)
                    if target_cmm < min_safe or target_cmm not in allowed_z:
                        raise DriveError("纯纠偏仅允许在安全跑图位与两套观测位高度间移动")
        if not self.arm_command_client.wait_for_service(timeout_sec=2.0):
            return False, "r1_base arm_command service is unavailable"
        # Qualify standstill at the station entrance, not between axes.
        if op != 3 and (reason := self._arm_stop_reason()):
            raise DriveError(reason)
        if op == 28:
            from .workcell_config import calibration
            live = self._read_arm_state()
            self._workcell_poses.tray_turntable.guard(live, time.monotonic(), calibration(live=live),
                                                      linked=True)
        req = ArmCommand.Request()
        req.op = int(op)
        req.axis = int(axis)
        req.target_cmm = int(target_cmm)
        req.speed = int(speed)
        req.accel = int(accel)
        req.goal = 0
        future = self.arm_command_client.call_async(req)
        if not self._wait_future(future, 3.0, cancelable=False):
            return False, "arm_command timed out"
        resp = future.result()
        if resp is None:
            return False, "arm_command returned no response"
        return bool(resp.success), str(resp.message)

    def _publish_station_twist(self, vx: float, vy: float, wz: float) -> None:
        if any((vx, vy, wz)):
            raise DriveError("工位视觉禁止直接下发速度")
        self.drive._publish_stop()

    def _publish_task_progress(self, grab_ok: int, place_ok: int, grab_total: int, place_total: int) -> None:
        msg = TaskProgress()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.grab_ok = max(0, int(grab_ok))
        msg.place_ok = max(0, int(place_ok))
        msg.grab_total = max(0, int(grab_total))
        msg.place_total = max(0, int(place_total))
        msg.source = "mission"
        self.task_progress_pub.publish(msg)

    def _on_station_visual_aligned(self, stage: str, align_res):
        cp = self.target
        if stage not in FIXED or cp is None or cp.stage != stage:
            raise DriveError(f"{stage} 不是当前固定站，禁止 Update_OPS")
        from .ops_calibration import pose_mm
        from .camera_ops_extrinsic import active, RUNTIME_RING_MM, STACK_MM, register_ground
        ext = active(getattr(getattr(self, "arm_executor", None), "poses", None))
        truth = getattr(align_res, "true_pose", None)
        limit = 1.2
        if (truth is None) != (ext is None):
            raise DriveError("当前外参与三环定位模式不一致，禁止 Update_OPS")
        if truth is not None:
            from .ring_assist import check_envelope
            from .station_nudge import safe_target
            stacked = (stage == "STORAGE_2" and not getattr(self, "_active_align_only", False)
                       and not getattr(align_res, "outer_rings", False))
            limit = STACK_MM if stacked else RUNTIME_RING_MM
            check_envelope(map_pose(cp), truth)
            safe_target(self.drive.field, truth, truth, exact=True)
            if not self._ops_corrector.cfg.correct_yaw or len(align_res.ring_pixels) != 3:
                raise DriveError("三环绝对定位要求三个地面点及 OPS 偏航修正")
            fit = register_ground(ext, stage, align_res.ring_pixels, stacked=stacked)
            if (distance(fit.true_pose, truth) > 1.e-8 or abs(wrap(fit.true_pose.yaw-truth.yaw)) > 1.e-8
                    or abs(fit.max_mm-align_res.xy_mm) > 1.e-6 or abs(fit.angle_deg-align_res.angle_deg) > 1.e-6):
                raise DriveError("三环真值或残差与静态观测不一致，禁止 Update_OPS")
        # A direct frame reports 3-point shape residuals, not a parking
        # error. Check local angular scatter, not the independently verified mount angle.
        if (not align_res.aligned or align_res.stage != stage or align_res.fallback
                or not 0. <= align_res.xy_mm <= limit
                or not 0. <= align_res.angle_deg <= (math.degrees(math.atan2(limit, 138.))+.1 if truth is not None else .4)):
            raise DriveError("固定站视觉残差未达标，禁止 Update_OPS")
        self._wait_arm_window()
        with self._ops_lock:
            res = self._ops_corrector.update_from_window(
                stage, truth if truth is not None else map_pose(cp), self._station_samples,
                aligned=not self._execution_pose_blocker(),
            )
            self._last_absolute_ops = res if truth is not None else None
        if res.accepted:
            self._publish_map_to_odom()
        if self.recorder.active:
            event = {"type": "ops_update", "steps": align_res.steps, **res.as_dict()}
            if truth is not None:
                event.update(true_pose=pose_mm(truth), max_residual_mm=align_res.xy_mm)
            record = getattr(self.recorder, "record_station_event", self.recorder.record_diag_event)
            record(event)
        if res.accepted:
            self.drive.checkpoint_reached()
            self._rough2_health = self._station_faults if stage == "ROUGH_2" else None
            self.get_logger().info(
                f"[Update_OPS] {stage} 迭代 {align_res.steps}，修正 "
                f"({res.dx_mm:+.2f} mm, {res.dy_mm:+.2f} mm, {res.dyaw_deg:+.3f}°)"
            )
        self._publish_ops_calibration_status()
        if not res.accepted:
            self._rough2_health = None
            raise DriveError(f"{stage} Update_OPS 被拒绝 ({res.reason})，取消抓放")
        return res

    def _run_station_checkpoint(self, stage: str) -> None:
        handlers = {
            "RAW_PICK_1": lambda t: self.station_ops.run_raw_pick(t.batch1),
            "ROUGH_1": lambda t: self.station_ops.run_rough_station(t.batch1),
            "STORAGE_1": lambda t: self.station_ops.run_storage_station(t.batch1),
            "RAW_PICK_2": lambda t: self.station_ops.run_raw_pick(t.batch2),
            "ROUGH_2": lambda t: self.station_ops.run_rough_station(t.batch2),
            "STORAGE_2": lambda t: self.station_ops.run_storage_station(t.batch2),
        }
        handler = handlers.get(stage)
        if handler is None:
            return
        if self._parsed_task is None:
            if not self.task_code:
                raise DriveError(f"{stage} 需要有效的任务码")
            self._parsed_task = parse_task_code(self.task_code)
        try:
            handler(self._parsed_task)
        finally:
            self._publish_station_twist(0.0, 0.0, 0.0)

    def _wait_cancelable(self, seconds: float) -> bool:
        return not self._cancel_event.wait(max(0.0, seconds))

    def _set_base_motion(self, enabled: bool) -> tuple[bool, str]:
        if not self.base_motion_client.wait_for_service(timeout_sec=2.0):
            return False, "r1_base motion service is unavailable"
        request = SetMotionEnabled.Request()
        request.enabled = bool(enabled)
        future = self.base_motion_client.call_async(request)
        if not self._wait_future(future, 3.0, cancelable=False):
            return False, "r1_base motion service timed out"
        response = future.result()
        if response is None:
            return False, "r1_base motion service returned no response"
        return bool(response.success), str(response.message)

    def _run_pre_scan_maneuver(self, zone: int) -> tuple[bool, str]:
        if not bool(self.get_parameter("pre_scan_maneuver").value):
            return True, ""
        start = ops_start(self.mission.start_zones[zone], getattr(self.drive, "ops_mount_yaw_deg", 0.))
        departure, rotated = startup_scan_poses(
            start,
            float(self.get_parameter("pre_scan_departure_m").value),
            float(self.get_parameter("pre_scan_clockwise_deg").value),
        )
        steps = (
            (
                "PRE_SCAN_DEPART",
                Checkpoint(
                    name="开局扫描前进",
                    stage="PRE_SCAN_DEPART",
                    x=departure.x,
                    y=departure.y,
                    yaw_deg=departure.yaw_deg,
                    timeout_s=30.0,
                ),
            ),
            (
                "PRE_SCAN_ROTATE_CW",
                Checkpoint(
                    name="开局扫描顺时针旋转",
                    stage="PRE_SCAN_ROTATE_CW",
                    x=rotated.x,
                    y=rotated.y,
                    yaw_deg=rotated.yaw_deg,
                    timeout_s=30.0,
                ),
            ),
        )
        for stage, checkpoint in steps:
            if self._cancel_event.is_set():
                return False, "mission canceled"
            self.target = checkpoint
            self.stage = stage
            self._publish_status()
            ok, error = self.drive.run_connector(map_pose(checkpoint), checkpoint.timeout_s)
            if not ok:
                return False, error
        return self._wait_cancelable(
            float(self.get_parameter("pre_scan_settle_s").value)
        ), "scan pose not settled"

    def _clear_costmaps(self) -> None:
        self._trigger(self.clear_scan_client, 2.0, "clearing frozen scan")
        # Let the empty observation replace the previous point cloud before
        # resetting the marked cells in both costmaps.
        self._wait_cancelable(0.3)
        for client in (self.clear_global_client, self.clear_local_client):
            if not client.wait_for_service(timeout_sec=1.5):
                raise DriveError("costmap clear service unavailable")
            future = client.call_async(ClearEntireCostmap.Request())
            if not self._wait_future(future, 2.0):
                raise DriveError("costmap clear request timed out")
            future.result()
        self._wait_cancelable(0.5)

    @contextmanager
    def _navigation_setup_timer(self):
        started = time.monotonic()
        try:
            yield
        finally:
            self.recorder.record_navigation_setup_duration(time.monotonic() - started)

    def _execute_with_bus(self, goal_handle):
        lease = try_bus()
        if lease is None:
            with self._mission_lock:
                self._mission_start_pending = False
            return self._mission_failed(goal_handle, RunMission.Result(), "机械臂正在示教或移动")
        with lease:
            try:
                return self._execute_mission(goal_handle)
            finally:
                self._qr_ready_at = None

    def _execute_mission(self, goal_handle):
        request = goal_handle.request
        result = RunMission.Result()
        requested_align = bool(self.get_parameter("station_align_only").value)
        sync_required = getattr(self, "_ops_scale_client", None) is not None
        self._active_align_only = not self.enable_station_ops and requested_align
        with self._mission_lock:
            self.selected_zone = int(request.start_zone)
            if self._planned_zone != self.selected_zone:
                self._planned_path = None
                self._planned_zone = None
                self._route_length_m = 0.0
            sequence = self.mission.checkpoint_sequence(self.selected_zone)
            self.total = len(sequence)
            self.current_index = 0
            self.target = None
            self._distance_remaining = math.nan
            self.task_code = ""
            self._task_code_event.clear()
            self.state = STATE_SELECTED if sync_required else STATE_RUNNING
            self._rough2_health = None
            self._bench.invalidate()
            self._start_samples = ()
            self._odom_stats = _OdomStats()
            self._ops_synced_boot = None
            self.stage = "SYNC_OPS" if sync_required else "STARTING"
        manage_motion = bool(self.get_parameter("enable_motion_on_start").value)
        motion_requested = False
        self._last_diag_anomaly_key = None
        self.recorder.start_run(
            start_zone=self.selected_zone,
            controller_mode=self.drive.controller_mode,
            total_checkpoints=len(sequence),
            start_diag=self._latest_base_diag,
        )
        self.drive.set_sample_callback(self.recorder.record_sample)
        try:
            with self._navigation_setup_timer():
                if self.enable_station_ops and requested_align:
                    raise DriveError("比赛档 stations-* 禁止启用纯纠偏开关")
                cfg = refresh_geometry(self)
                alpha = cfg.ops_mount_yaw_deg
                sequence = ops_sequence(sequence, alpha)
                calibration = dict(cfg.snapshot(), status="offline")
                if sync_required:
                    try:
                        calibration = synchronize(self, cfg)
                    except Exception as exc:
                        self.recorder.set_config_snapshot({
                            "ops_calibration": dict(cfg.snapshot(), status="failed", error=str(exc))})
                        raise
                    with self._mission_lock:
                        self._start_samples = ()
                        self.state = STATE_RUNNING
                        self.stage = "STARTING"
                snapshot = self._build_config_snapshot()
                snapshot["ops_calibration"] = calibration
                snapshot.setdefault("mission_node", {})["station_align_only"] = requested_align
                self.recorder.set_config_snapshot(snapshot)
                if reason := self._drive_stop_reason():
                    return self._mission_failed(goal_handle, result, reason)
                if self.ops_local_origin:
                    if not self.publish_map_to_odom:
                        raise DriveError("local OPS origin requires mission map→odom TF")
                    self._odom_zone = self.selected_zone
                    start = ops_start(self.mission.start_zones[self.selected_zone], alpha)
                    with self._ops_lock:
                        self._ops_corrector.reset_to_start_zone(start, self.ops_reset_ros_yaw_deg)
                    self._publish_map_to_odom()
                    self._publish_ops_calibration_status()
                    reading = self.drive.departure_pose()[0] if self.drive.ops_fast_route else self._drive_reading()
                    if (
                        reading is None
                        or math.hypot(reading.pose.x - start.x, reading.pose.y - start.y) > 0.04
                        or abs(wrap(reading.pose.yaw - math.radians(start.yaw_deg))) > math.radians(5)
                    ):
                        raise DriveError("请将车放回所选启停区，按起始朝向摆正并清零 OPS")
                else:
                    with self._ops_lock:
                        self._ops_corrector.reset_identity()
                    self._publish_map_to_odom()
                    self._publish_ops_calibration_status()
                self._clear_costmaps()
                self.drive.prepare()
                self.drive.set_sample_callback(self.recorder.record_sample)
                field = self.drive.snapshot()
                if reason := self._drive_stop_reason():
                    return self._mission_failed(goal_handle, result, reason)

                start = map_pose(ops_start(self.mission.start_zones[self.selected_zone], alpha))
                if not self.ops_local_origin:
                    reading = self._drive_reading()
                    if reading is None:
                        raise DriveError("OPS odometry unavailable or stale")
                    start = reading.pose
                # Validate the nominal mission before enabling the drive.
                self._store_route(self._plan_route(field, start, sequence,
                                                   recover_start=not self.ops_local_origin,
                                                   executing=True))
                if self.enable_station_ops:
                    # Read the operator setting once per run. A parameter
                    # change cannot authorise a fallback during a mission.
                    self.stacking_fallback_to_ops = bool(
                        self.get_parameter("stacking_fallback_to_ops").value)
                    preflight(self, load_workcell_poses(self._poses_path, require_saved=True,
                                                         live=self._read_arm_state()))
                    self._prepare_workcell(require_tray=True)
                elif self._active_align_only:
                    live = self._read_arm_state()
                    self._workcell_poses = alignment_views(self._poses_path, live)
                    preflight(self, self._workcell_poses, align_only=True)
                    self._prepare_workcell(require_tray=False)
                else:
                    self._prepare_plain_travel()
                if self.ops_local_origin and self.drive.ops_fast_route:
                    self._align_start_heading(snapshot)
                if sync_required and (reason := self._drive_stop_reason()):
                    raise DriveError(reason)
                if manage_motion:
                    motion_requested = True
                    ok, message = self._set_base_motion(True)
                    if not ok:
                        return self._mission_failed(goal_handle, result, message)
            return self._execute_sequence(
                goal_handle, request, result, sequence
            )
        except Exception as exc:
            self.get_logger().error(f"mission failed: {exc}")
            return self._mission_failed(goal_handle, result, str(exc))
        finally:
            self.drive.set_sample_callback(None)
            try:
                try:
                    self.drive.stop()
                finally:
                    if not result.success and (self._active_align_only or
                                               getattr(getattr(self, "arm_executor", None), "_sent", None)):
                        try:
                            self.arm_executor.stop_issued_axes()
                        except Exception as exc:
                            self.get_logger().error(f"机械臂停止未确认 {exc}")
                if motion_requested and rclpy.ok():
                    ok, message = self._set_base_motion(False)
                    if not ok:
                        self.get_logger().error(f"failed to disable base motion: {message}")
            finally:
                try:
                    self.recorder.set_task_code(self.task_code)
                    run_status = STATE_NAMES.get(self.state, "UNKNOWN")
                    run_error = "" if self.state == STATE_COMPLETED else result.message
                    odom = self._odom_stats.snapshot()
                    saved = self.recorder.finish_run(
                        status=run_status,
                        error_message=run_error,
                        longest_lateral_mm=self.drive.lateral.longest * 1000.0,
                        total_replans=self.drive.replans,
                        end_diag={**(self._latest_base_diag or {}), **odom},
                    )
                    self.get_logger().info(f"OPS odom_count={odom['odom_count']} "
                                           f"odom_max_gap_ms={odom['odom_max_gap_ms']} "
                                           f"odom_last_rejection={odom['odom_last_rejection']!r}")
                    if saved is not None:
                        self.get_logger().info(
                            f"run telemetry saved to {saved['report_path']}"
                            + (
                                f" (summary: {saved['summary_csv_path']})"
                                if saved.get("summary_csv_path")
                                else ""
                            )
                        )
                except Exception as exc:
                    self.get_logger().warn(f"failed to write run telemetry: {exc}")
                with self._mission_lock:
                    self._active_align_only = False
                    self._ops_synced_boot = None
                    self._mission_start_pending = False

    def _mission_failed(self, goal_handle, result, message, code=1):
        result.success = False
        # The event is set in the cancel callback just before rclpy moves
        # the server goal to CANCELING.
        if self._cancel_event.is_set() and not goal_handle.is_cancel_requested:
            deadline = time.monotonic() + 0.2
            while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
        if goal_handle.is_cancel_requested:
            result.error_code = 2
            result.message = "mission canceled"
            self.state = STATE_CANCELED
            self.stage = "CANCELED"
            goal_handle.canceled()
        else:
            result.error_code = code
            result.message = message
            self.state = STATE_ERROR
            self.stage = f"ERROR:{self.target.stage}" if self.target else "ERROR:START"
            goal_handle.abort()
        self._plan_message = result.message
        self._publish_status()
        return result

    def _execute_sequence(self, goal_handle, request, result, sequence):
        self._parsed_task = None
        align_only = getattr(self, "_active_align_only", False)
        if self.enable_station_ops:
            self.station_ops.reset_progress(grab_total=12, place_total=12)
        if request.perform_startup_scan:
            with self._navigation_setup_timer():
                ok, error = self._run_pre_scan_maneuver(self.selected_zone)
                if not ok:
                    return self._mission_failed(goal_handle, result, f"pre-scan maneuver: {error}")
            self.stage = "STARTUP_SCAN"
            self._publish_status()
            if reason := self._drive_stop_reason():
                return self._mission_failed(goal_handle, result, reason)
            with self._navigation_setup_timer():
                self._trigger(self.startup_scan_client, 10.0, "startup scan")
                self._wait_cancelable(float(self.get_parameter("post_scan_costmap_wait_s").value))
                if reason := self._drive_stop_reason():
                    return self._mission_failed(goal_handle, result, reason)
                field = self.drive.snapshot()
                moved_for_scan = bool(self.get_parameter("pre_scan_maneuver").value)
                if self.ops_local_origin and not moved_for_scan:
                    start = map_pose(ops_start(self.mission.start_zones[self.selected_zone],
                                               getattr(self.drive, "ops_mount_yaw_deg", 0.)))
                else:
                    sample = self._drive_reading()
                    if sample is None:
                        raise DriveError("OPS odometry unavailable or stale after startup scan")
                    start = sample.pose
                self._store_route(self._plan_route(field, start, sequence, recover_start=True,
                                                   executing=True),
                                  after_scan=True)

        for index, checkpoint in enumerate(sequence):
            if reason := self._drive_stop_reason():
                return self._mission_failed(goal_handle, result, reason)

            self.current_index = index
            self.target = checkpoint
            self.stage = f"NAVIGATING:{checkpoint.stage}"
            self._publish_status()
            def update_leg(leg):
                legs = list(self._legs)
                legs[index] = leg
                self._store_route(legs, after_scan=request.perform_startup_scan, from_index=index)

            with self._navigation_setup_timer():
                if self.drive.ops_fast_route:
                    if index == 0 and checkpoint.stage == "QR_SCAN":
                        reading, _ = self.drive.departure_pose()
                    else:
                        reading = self._drive_reading()
                    if reading is None:
                        return self._mission_failed(goal_handle, result, "OPS unavailable before fast leg")
                    try:
                        field = self.drive.snapshot()
                        current_leg = self._legs[index]
                        try:
                            current_leg.validate(field, reading.pose)
                        except (AttributeError, ValueError):
                            update_leg(self.drive.plan_leg(
                                field, reading.pose, map_pose(checkpoint), recover=True, stage=checkpoint.stage,
                            ))
                    except DriveError as exc:
                        return self._mission_failed(goal_handle, result, str(exc))
                elif bool(self.get_parameter("replan_each_leg").value):
                    reading = self._drive_reading()
                    if reading is not None:
                        try:
                            leg = self.drive.plan_leg(
                                self.drive.field,
                                reading.pose,
                                map_pose(checkpoint),
                                recover=True,
                                round_start=True,
                                stage=checkpoint.stage,
                            )
                        except DriveError as exc:
                            if self.drive.centered_stage(checkpoint.stage):
                                return self._mission_failed(goal_handle, result, str(exc))
                            self.get_logger().warn(
                                f"{checkpoint.name}: measured-pose replan failed; "
                                f"using preview leg: {exc}"
                            )
                        else:
                            update_leg(leg)

            drive_kwargs = {"stage": checkpoint.stage}
            if checkpoint.stage == "QR_SCAN":
                drive_kwargs["xy_tol"] = 0.012
                drive_kwargs["yaw_tol"] = math.radians(2.0)
            elif (self.enable_station_ops or align_only) and self.enable_visual_align and checkpoint.stage in RAW + FIXED:
                # OPS/MPPI delivers chassis within 15mm/2deg; visual align finishes sub-1.2mm lock + Update_OPS.
                drive_kwargs["xy_tol"] = 0.015
                drive_kwargs["yaw_tol"] = math.radians(2.0)
            ok, error = self.drive.run(
                self._legs[index], checkpoint.timeout_s, update_leg, **drive_kwargs
            )
            if not ok:
                self.recorder.record_leg(
                    index=index,
                    stage=checkpoint.stage,
                    name=checkpoint.name,
                    target_pose=map_pose(checkpoint),
                    metrics=self.drive.last_leg_metrics,
                    ok=False,
                    error=error,
                    dwell_s=0.0,
                )
                return self._mission_failed(goal_handle, result, error)
            self.drive.checkpoint_reached()

            scan = self.enable_station_ops and checkpoint.stage == "QR_SCAN"
            session_scan = scan and self.enable_visual_align
            if scan and not session_scan:
                self._begin_qr_view()
            if scan or (checkpoint.wait_for_task_code and request.wait_for_task_code):
                self.state = STATE_WAITING_QR
                self.stage = "WAITING_QR"
                self._publish_status()
                if session_scan:
                    try:
                        session = self._make_station_session("QR_SCAN")
                        self.task_code = session.scan(
                            self._reset_qr_capture, self._read_confirmed_qr, checkpoint.timeout_s)
                    except Exception as exc:
                        self.recorder.record_leg(index=index, stage=checkpoint.stage, name=checkpoint.name,
                            target_pose=map_pose(checkpoint), metrics=self.drive.last_leg_metrics,
                            ok=False, error=str(exc), dwell_s=0.)
                        return self._mission_failed(goal_handle, result, str(exc), code=3)
                elif not self._wait_task_code(checkpoint.timeout_s):
                    self.recorder.record_leg(
                        index=index,
                        stage=checkpoint.stage,
                        name=checkpoint.name,
                        target_pose=map_pose(checkpoint),
                        metrics=self.drive.last_leg_metrics,
                        ok=False,
                        error="task code timeout",
                        dwell_s=0.0,
                    )
                    return self._mission_failed(goal_handle, result, "task code timeout", code=3)
                self.recorder.set_task_code(self.task_code)
                if self.enable_station_ops:
                    try:
                        self._parsed_task = parse_task_code(self.task_code)
                    except ValueError as exc:
                        return self._mission_failed(goal_handle, result, f"invalid task code: {exc}", code=3)
                if scan and not session_scan:
                    self.arm_executor.move_to_travel()
                self.state = STATE_RUNNING
                self.stage = "QR_RECEIVED"
                self._publish_status()

            if (self.enable_station_ops or align_only) and checkpoint.stage in RAW + FIXED:
                self._wait_arm_window()
                self.stage = f"WORKCELL:{checkpoint.stage}"
                self._publish_status()
                try:
                    if align_only:
                        self.station_ops.run_align_only(checkpoint.stage)
                    else:
                        self._run_station_checkpoint(checkpoint.stage)
                except Exception as exc:
                    self.recorder.record_leg(
                        index=index,
                        stage=checkpoint.stage,
                        name=checkpoint.name,
                        target_pose=map_pose(checkpoint),
                        metrics=self.drive.last_leg_metrics,
                        ok=False,
                        error=str(exc),
                        dwell_s=0.0,
                    )
                    return self._mission_failed(goal_handle, result, str(exc))

            # Only shorten the scripted pause after a completed workcell step.
            # Keep the OPS rest checks and navigation-only timing untouched.
            dwell_s = station_dwell(checkpoint.dwell_s, self.enable_station_ops and not align_only)
            if not self._wait_cancelable(dwell_s):
                self.recorder.record_leg(
                    index=index,
                    stage=checkpoint.stage,
                    name=checkpoint.name,
                    target_pose=map_pose(checkpoint),
                    metrics=self.drive.last_leg_metrics,
                    ok=False,
                    error="mission canceled",
                    dwell_s=0.0,
                )
                return self._mission_failed(goal_handle, result, "mission canceled")
            self.recorder.record_leg(
                index=index,
                stage=checkpoint.stage,
                name=checkpoint.name,
                target_pose=map_pose(checkpoint),
                metrics=self.drive.last_leg_metrics,
                ok=True,
                dwell_s=dwell_s,
            )

        result.success = True
        result.error_code = 0
        result.message = "mission completed"
        self.current_index = self.total
        self.stage = "COMPLETED"
        self.state = STATE_COMPLETED
        self._publish_status()
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    # Keep workers for the mission action, service replies and feedback while
    # limiting concurrent Python work on the two competition cores.
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.mission_server.destroy()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
