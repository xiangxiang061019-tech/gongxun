#!/usr/bin/env python3
"""Nav2 checkpoint mission manager for the intelligent-transport robot."""

from __future__ import annotations

from itertools import pairwise
import json
import math
import os
import struct
import threading
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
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

from .arm_executor import (
    ArmWorkcellExecutor,
    DEFAULT_POSES_PATH,
    load_workcell_poses,
)
from .drive_plan import Pose, distance, wrap
from .lattice_plan import LATTICE_RESOLUTION
from .mission_drive import DriveError, MissionDrive, Reading, twist, yaw
from .ops_calibration import OpsDriftCorrector, OpsUpdateConfig
from .run_recorder import RunRecorder, load_config_snapshot
from .station_ops import StationOpsRunner
from .task_code import parse_task_code
from .visual_align import DEFAULT_ALIGN_CONFIG_PATH, load_align_config

from .mission_definition import (
    Checkpoint,
    MissionDefinition,
    load_mission_definition,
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
        self.declare_parameter("enable_visual_align", True)
        self.declare_parameter("enable_ops_drift_update", True)
        self.declare_parameter(
            "ops_straight", False,
            ParameterDescriptor(description="Use OPS-only stop-turn-straight control", read_only=True),
        )
        self.ops_straight = bool(self.get_parameter("ops_straight").value)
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
        self.task_sub = self.create_subscription(
            TaskCode,
            "/r1/task_code",
            self._on_task_code,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Bool,
            "/r1/base/pose_valid",
            self._on_base_pose_valid,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Odometry,
            "/odom",
            self._on_odom,
            20,
            callback_group=self.callback_group,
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

        self.enable_station_ops = bool(self.get_parameter("enable_station_ops").value)
        self.enable_visual_align = bool(self.get_parameter("enable_visual_align").value)
        self._ops_lock = threading.Lock()
        self._ops_corrector = OpsDriftCorrector(
            OpsUpdateConfig(
                enabled=(not self.ops_straight and bool(self.get_parameter("enable_ops_drift_update").value)),
                max_xy_corr_m=float(self.get_parameter("ops_update_max_xy_m").value),
                max_yaw_corr_deg=float(self.get_parameter("ops_update_max_yaw_deg").value),
                correct_yaw=bool(self.get_parameter("ops_update_correct_yaw").value),
            )
        )
        align_path = str(self.get_parameter("station_align_config").value or "").strip() or DEFAULT_ALIGN_CONFIG_PATH
        poses_path = str(self.get_parameter("workcell_poses_config").value or "").strip() or DEFAULT_POSES_PATH
        self._align_cfg = load_align_config(align_path)
        self._workcell_poses = load_workcell_poses(poses_path)
        self._station_lock = threading.Lock()
        self._vision_turntable: dict | None = None
        self._vision_pickup: dict | None = None
        self._vision_rings: dict | None = None
        self._vision_materials: list[dict] = []
        self._vision_materials_mono: float = float("-inf")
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
            stop_requested=self._drive_stop_reason,
            sleep_fn=self._sleep_interruptible,
        )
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
            on_visual_aligned=self._on_station_visual_aligned,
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
        self.drive.ops_straight = self.ops_straight
        self.recorder = RunRecorder(
            log_dir=str(self.get_parameter("run_log_dir").value),
            log_file=str(self.get_parameter("run_log_file").value),
            record_trajectory=bool(self.get_parameter("record_trajectory").value),
        )
        self.mission_server = ActionServer(
            self,
            RunMission,
            "/r1/run_mission",
            execute_callback=self._execute_mission,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self.callback_group,
        )

        self.tf_broadcaster = TransformBroadcaster(self)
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
        tracker = ("OPS stop-turn-straight" if self.ops_straight else
                   "curvature profile + OPS" if self.drive.profile_tracking else "MPPI Omni")
        self.get_logger().info(
            f"loaded mission with {len(self.mission.checkpoints)} checkpoints; tracker: {tracker}"
        )

    def _on_goal(self, goal_request):
        with self._mission_lock:
            if (
                self._selection_busy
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
            if self._selection_busy:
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
                field = self.drive.nominal_field(self._static_map)
                start = map_pose(self.mission.start_zones[self.selected_zone])
                sequence = self.mission.checkpoint_sequence(self.selected_zone)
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
        if message.text:
            self.task_code = message.text
            self._task_code_event.set()
            self._publish_status()

    def _on_odom(self, message: Odometry) -> None:
        if message.header.frame_id != self.odom_frame or message.child_frame_id != self.base_frame:
            return
        p = message.pose.pose.position
        velocities = message.twist.twist
        pose = Pose(p.x, p.y, yaw(message.pose.pose.orientation))
        speed = (velocities.linear.x, velocities.linear.y, velocities.angular.z)
        if all(math.isfinite(value) for value in (*pose, *speed)):
            self._odometry = Reading(pose, speed, time.monotonic())

    def _drive_reading(self) -> Reading | None:
        sample = self._odometry
        if (
            sample is None
            or time.monotonic() - sample.stamp > 0.20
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

    def _drive_stop_reason(self) -> str:
        return "mission canceled" if self._cancel_event.is_set() else self._execution_pose_blocker()

    def _on_base_pose_valid(self, message: Bool) -> None:
        self._pose_signal = (bool(message.data), time.monotonic())

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for st in message.status:
            kv = {item.key: item.value for item in st.values}
            if not any(k in kv for k in ("wheel_rpm", "safety_flags", "motor_ready")):
                continue
            level = st.level[0] if isinstance(st.level, (bytes, bytearray)) and st.level else int(st.level or 0)
            diag = {
                "message": str(st.message),
                "level": level,
                "motor_ready": kv.get("motor_ready"),
                "link_alive": kv.get("link_alive"),
                "emergency_stop": kv.get("emergency_stop"),
                "safety_flags": kv.get("safety_flags"),
                "ops_flags": kv.get("ops_flags"),
                "protocol_crc_errors": kv.get("protocol_crc_errors"),
                "tx_errors": kv.get("tx_errors"),
                "lower_bad_frames": kv.get("lower_bad_frames"),
                "lower_rx_overruns": kv.get("lower_rx_overruns"),
                "actual_valid_mask": kv.get("actual_valid_mask"),
                "pose_valid": kv.get("pose_valid"),
                "motion_blocker": kv.get("motion_blocker"),
            }
            self._latest_base_diag = diag
            safety_trip = False
            if diag["safety_flags"]:
                try:
                    safety_trip = bool(int(diag["safety_flags"], 16) & 0x15)
                except ValueError:
                    safety_trip = True
            is_anomaly = (
                diag["emergency_stop"] == "True"
                or safety_trip
                or diag["motor_ready"] == "False"
                or (diag["message"] not in ("ready", ""))
            )
            anomaly_key = (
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
        snapshot["ops_navigation"] = {
            "ops_straight": self.ops_straight,
            "ops_local_origin": self.ops_local_origin,
            "ops_reset_ros_yaw_deg": self.ops_reset_ros_yaw_deg,
            "station_pose_correction": self._ops_corrector.cfg.enabled,
        }
        return snapshot

    def _execution_pose_blocker(self) -> str:
        valid, received_at = self._pose_signal
        if (self.ops_straight or bool(self.get_parameter("require_pose_valid").value)) and (
            not valid or time.monotonic() - received_at > POSE_SIGNAL_MAX_AGE_S
        ):
            return "OPS 定位未就绪，不能启动实车"
        return ""

    def _wait_future(
        self, future, timeout_s: float, *, cancelable: bool = True
    ) -> bool:
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not future.done():
            if cancelable and self._cancel_event.is_set():
                return False
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)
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
        self.ops_cal_status_pub.publish(String(data=json.dumps(summary, ensure_ascii=False)))

    def _plan_route(self, field, start, sequence, *, recover_start=False, executing=False):
        legs = []
        zone = self.mission.start_zones.get(self.selected_zone)
        origin = map_pose(zone) if zone is not None else None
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
        if self.ops_straight:
            label = "OPS 分段直线路线"
        self._plan_message = f"{label}：{self._route_length_m:.2f} m"
        if hasattr(self, "recorder"):
            self.recorder.set_planned_route_length(self._route_length_m)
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
        items = [
            {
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
            self._vision_materials = items
            self._vision_materials_mono = time.monotonic()

    def _read_materials(self) -> list[dict]:
        with self._station_lock:
            if (time.monotonic() - self._vision_materials_mono) > 1.0:
                return []
            return [dict(item) for item in self._vision_materials]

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
                "homed": bool(flags & 0x01),
                "moving": bool(flags & 0x02),
                "arrived": bool(flags & 0x04),
                "bus_faulted": bool(bus_flags & 0x01),
                "motion_blocked": bool(bus_flags & 0x02),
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
        flags, mask = struct.unpack_from("<BB", raw, 0)
        with self._station_lock:
            self._lower_gripper_cal = {
                "active": bool(flags & 0x01),
                "valid": bool(flags & 0x02),
                "captured_mask": int(mask),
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

    def _send_arm_cmd(self, op: int, axis: int, target_cmm: int = 0, speed: int = 0, accel: int = 0) -> tuple[bool, str]:
        if not self.arm_command_client.wait_for_service(timeout_sec=2.0):
            return False, "r1_base arm_command service is unavailable"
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
        self.drive.output.publish(twist((float(vx), float(vy), float(wz))))

    def _publish_task_progress(self, grab_ok: int, place_ok: int, grab_total: int, place_total: int) -> None:
        msg = TaskProgress()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.grab_ok = max(0, int(grab_ok))
        msg.place_ok = max(0, int(place_ok))
        msg.grab_total = max(0, int(grab_total))
        msg.place_total = max(0, int(place_total))
        msg.source = "mission"
        self.task_progress_pub.publish(msg)

    def _on_station_visual_aligned(self, stage: str, align_res) -> None:
        target_cp = self.target
        if target_cp is None or target_cp.stage != stage:
            self.get_logger().warn(f"[Update_OPS] skipping {stage}: current target mismatch ({target_cp})")
            return
        sample = self._odometry
        with self._ops_lock:
            res = self._ops_corrector.update_from_station(
                stage,
                map_pose(target_cp),
                sample.pose if sample is not None else None,
                sample.velocity if sample is not None else (0.0, 0.0, 0.0),
                sample.stamp if sample is not None else None,
                aligned=bool(align_res.aligned),
            )
        if res.accepted:
            self._publish_map_to_odom()
            self.drive.checkpoint_reached()
            self.get_logger().info(
                f"[Update_OPS] {stage}: cleared drift dx={res.dx_mm:+.1f}mm dy={res.dy_mm:+.1f}mm "
                f"dist={res.dist_mm:.1f}mm dyaw={res.dyaw_deg:+.2f}deg"
            )
        elif res.reason in ("stage_not_allowed", "disabled"):
            self.get_logger().info(
                f"[Update_OPS] {stage}: skipped ({res.reason}), observed drift "
                f"dist={res.dist_mm:.1f}mm dyaw={res.dyaw_deg:+.2f}deg"
            )
        else:
            self.get_logger().warn(
                f"[Update_OPS] {stage}: REJECTED ({res.reason}), drift "
                f"dist={res.dist_mm:.1f}mm dyaw={res.dyaw_deg:+.2f}deg"
            )
        if self.recorder.active:
            self.recorder.record_diag_event({"type": "ops_update", **res.as_dict()})
        self._publish_ops_calibration_status()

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
        start = self.mission.start_zones[zone]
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

    def _execute_mission(self, goal_handle):
        request = goal_handle.request
        result = RunMission.Result()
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
            self.state = STATE_RUNNING
            self.stage = "STARTING"
        manage_motion = bool(self.get_parameter("enable_motion_on_start").value)
        motion_requested = False
        self._last_diag_anomaly_key = None
        self.recorder.start_run(
            start_zone=self.selected_zone,
            controller_mode=("ops_straight" if self.ops_straight else
                             "profile" if self.drive.profile_tracking else "mppi"),
            total_checkpoints=len(sequence),
            config_snapshot=self._build_config_snapshot(),
            start_diag=self._latest_base_diag,
        )
        self.drive.set_sample_callback(self.recorder.record_sample)
        try:
            if reason := self._drive_stop_reason():
                return self._mission_failed(goal_handle, result, reason)
            if self.ops_local_origin:
                if not self.publish_map_to_odom:
                    raise DriveError("local OPS origin requires mission map→odom TF")
                self._odom_zone = self.selected_zone
                start = self.mission.start_zones[self.selected_zone]
                with self._ops_lock:
                    self._ops_corrector.reset_to_start_zone(start, self.ops_reset_ros_yaw_deg)
                self._publish_map_to_odom()
                self._publish_ops_calibration_status()
                reading = self._drive_reading()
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

            start = map_pose(self.mission.start_zones[self.selected_zone])
            if not self.ops_local_origin:
                reading = self._drive_reading()
                if reading is None:
                    raise DriveError("OPS odometry unavailable or stale")
                start = reading.pose
            # Validate the nominal mission before enabling the drive.
            self._store_route(self._plan_route(field, start, sequence,
                                               recover_start=not self.ops_local_origin,
                                               executing=True))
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
                self.drive.stop()
                if motion_requested and rclpy.ok():
                    ok, message = self._set_base_motion(False)
                    if not ok:
                        self.get_logger().error(f"failed to disable base motion: {message}")
            finally:
                try:
                    self.recorder.set_task_code(self.task_code)
                    run_status = STATE_NAMES.get(self.state, "UNKNOWN")
                    run_error = "" if self.state == STATE_COMPLETED else result.message
                    saved = self.recorder.finish_run(
                        status=run_status,
                        error_message=run_error,
                        longest_lateral_mm=self.drive.lateral.longest * 1000.0,
                        total_replans=self.drive.replans,
                        end_diag=self._latest_base_diag,
                    )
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
        if self.enable_station_ops:
            self.station_ops.reset_progress(grab_total=12, place_total=12)
        if request.perform_startup_scan:
            ok, error = self._run_pre_scan_maneuver(self.selected_zone)
            if not ok:
                return self._mission_failed(goal_handle, result, f"pre-scan maneuver: {error}")
            self.stage = "STARTUP_SCAN"
            self._publish_status()
            if reason := self._drive_stop_reason():
                return self._mission_failed(goal_handle, result, reason)
            self._trigger(self.startup_scan_client, 10.0, "startup scan")
            self._wait_cancelable(float(self.get_parameter("post_scan_costmap_wait_s").value))
            if reason := self._drive_stop_reason():
                return self._mission_failed(goal_handle, result, reason)
            field = self.drive.snapshot()
            moved_for_scan = bool(self.get_parameter("pre_scan_maneuver").value)
            if self.ops_local_origin and not moved_for_scan:
                start = map_pose(self.mission.start_zones[self.selected_zone])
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

            if bool(self.get_parameter("replan_each_leg").value):
                reading = self._drive_reading()
                if reading is None and self.ops_straight:
                    return self._mission_failed(goal_handle, result, "OPS: missing fresh waypoint pose")
                if reading is not None:
                    try:
                        leg = self.drive.plan_leg(
                            self.drive.field,
                            reading.pose,
                            map_pose(checkpoint),
                            recover=True,
                            round_start=True,
                        )
                    except DriveError as exc:
                        if self.ops_straight:
                            return self._mission_failed(goal_handle, result, f"{checkpoint.name}: {exc}")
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
            elif (
                self.enable_station_ops
                and self.enable_visual_align
                and checkpoint.stage in {
                    "RAW_PICK_1", "ROUGH_1", "STORAGE_1",
                    "RAW_PICK_2", "ROUGH_2", "STORAGE_2",
                }
            ):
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
            # Navigation-only benchmark: start at mission launch, finish after
            # the confirmed final stop. Log this separately from station runs.
            if (checkpoint.stage == "RETURN_TO_START" and not self.enable_station_ops
                    and not request.wait_for_task_code):
                self.recorder.mark_route_stopped()

            if checkpoint.wait_for_task_code and request.wait_for_task_code:
                self.state = STATE_WAITING_QR
                self.stage = "WAITING_QR"
                self._publish_status()
                if not self._wait_task_code(checkpoint.timeout_s):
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
                self.state = STATE_RUNNING
                self.stage = "QR_RECEIVED"
                self._publish_status()

            if self.enable_station_ops and checkpoint.stage in {
                "RAW_PICK_1", "ROUGH_1", "STORAGE_1",
                "RAW_PICK_2", "ROUGH_2", "STORAGE_2",
            }:
                self.stage = f"WORKCELL:{checkpoint.stage}"
                self._publish_status()
                try:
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

            if not self._wait_cancelable(checkpoint.dwell_s):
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
                dwell_s=checkpoint.dwell_s,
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
    executor = MultiThreadedExecutor(num_threads=12)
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
