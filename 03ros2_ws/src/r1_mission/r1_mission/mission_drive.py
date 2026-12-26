"""Run one competition leg with exclusive segment or velocity control."""

import ast
from dataclasses import dataclass
import math
from threading import Lock
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rcl_interfaces.srv import GetParameters

from .drive_plan import (
    DOCK_LATERAL_LIMIT, Field, GoalYawController, LATERAL_LIMIT, LateralTravel,
    Pose, SWEEP_MARGIN, TRACK_VY,
    distance, in_body, pose_velocity, wrap,
)
from .lattice_plan import LATTICE_RESOLUTION, checked_leg
from .fast_route import FastTracker, plan_fast, _home_reference
from .ops_arc import (
    ARC_CLEARANCE, BRAKE_DELAY, CENTER_STRAIGHT_SPEED, STOP_CTE, LaneEntry, OpsArcController, approach_speed,
    center_speed_scale, stopping_clearance,
)
from .ops_controller import (
    LINE_SETTINGS, OpsLineController, ops_pose_velocity, pending_translation, pivot_controller,
)
from .profile_tracker import TrackProfile
from .run_recorder import downsample_poses, signed_cross_track_error
from .wheel_progress import WheelProgress


FINAL_XY_TOL = 0.004
FINAL_YAW_TOL = math.radians(0.6)
STAGING_XY_TOL = 0.012
STAGING_YAW_TOL = math.radians(3.0)


@dataclass(frozen=True)
class Reading:
    pose: Pose
    velocity: tuple[float, float, float]
    stamp: float


class DriveError(RuntimeError):
    pass


class ReplanNeeded(DriveError):
    pass


class CorridorStop(DriveError):
    """A corridor guard must not be bypassed by retrying a different leg."""


DEPARTURE_MAX_AGE_S = .12
DEPARTURE_WAIT_S = .40


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def twist(values):
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = values
    return message


class MissionDrive:
    def __init__(self, node, frame, network, read_pose, stop_reason, feedback, callback_group):
        self.node = node
        self.frame = frame
        self.network = network
        self.read_pose = read_pose
        self.stop_reason = stop_reason
        self.feedback = feedback
        self.output = node.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.path_pub = node.create_publisher(Path, "/r1/execution_segment", 10)
        self.follow = ActionClient(node, FollowPath, "/follow_path",
                                   callback_group=callback_group)
        self.planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose",
                                    callback_group=callback_group)
        self.costmap = node.create_client(GetCostmap, "/global_costmap/get_costmap",
                                          callback_group=callback_group)
        self.footprint_clients = [
            node.create_client(
                GetParameters, f"/{name}/{name}/get_parameters", callback_group=callback_group
            )
            for name in ("global_costmap", "local_costmap")
        ]
        self.nav_command = None
        self.nav_sub = node.create_subscription(
            Twist, "/r1/nav2_cmd_vel", self._on_nav, 1, callback_group=callback_group
        )
        self._smoothed_cmd = (0.0, 0.0, 0.0)
        self._smoothed_cmd_stamp = None
        self._smoothed_history = ()
        self._smoothed_history_lock = Lock()
        self.cmd_sub = node.create_subscription(
            Twist, "/cmd_vel", self._on_smoothed_cmd, 1, callback_group=callback_group
        )
        self.field = None
        self.half_extents = None
        self.deadline = 0.0
        self.lateral = LateralTravel()
        self.goal_yaw = GoalYawController()
        self.last_reading = None
        self.unconfirmed_goal = False
        self.settled = False
        self.profile_tracking = False
        self.corridor_controller = "mppi"
        self.ops_center_arcs = False
        self.ops_fast_route = False
        self.segment_client = None
        self.ops_qr_reverse_speed = 0.
        self.f429_speed_scale = .75
        self.replans = 0
        self.slowed_for_clearance = 0
        self.last_leg_metrics = None
        self._sample_callback = None
        self._begin_leg_metrics("")

    def _on_nav(self, message):
        now = time.monotonic()
        last_stamp = getattr(self, "_last_nav_stamp", None)
        if getattr(self, "_leg_phase", "idle") == "mppi" and last_stamp is not None:
            dt_ms = (now - last_stamp) * 1000.0
            if 0.0 < dt_ms < 2000.0:
                self._mppi_cmd_count = getattr(self, "_mppi_cmd_count", 0) + 1
                self._mppi_dt_sum_ms = getattr(self, "_mppi_dt_sum_ms", 0.0) + dt_ms
                self._mppi_dt_max_ms = max(getattr(self, "_mppi_dt_max_ms", 0.0), dt_ms)
                if dt_ms > 80.0:
                    self._mppi_over_80ms = getattr(self, "_mppi_over_80ms", 0) + 1
        self._last_nav_stamp = now
        self.nav_command = (now, message.linear.x, message.linear.y, message.angular.z)

    def _on_smoothed_cmd(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        with self._smoothed_history_lock:
            now = time.monotonic()
            self._smoothed_cmd = values
            self._smoothed_cmd_stamp = now
            self._smoothed_history = (*self._smoothed_history[-15:], (now, values))

    @property
    def controller_mode(self):
        return "profile" if getattr(self, "profile_tracking", False) else getattr(self, "corridor_controller", "mppi")

    def centered_stage(self, stage):
        return (self.controller_mode == "ops" and getattr(self, "ops_center_arcs", False)
                and stage in {"RAW_PICK_1", "ROUGH_1", "STORAGE_1",
                              "RAW_PICK_2", "ROUGH_2", "STORAGE_2"})

    def _reason(self):
        return self.stop_reason() or (
            "navigation leg timed out" if time.monotonic() >= self.deadline else ""
        )

    def _read(self, check=True, *, waiting_at_start=False):
        if check and (reason := self._reason()):
            raise DriveError(reason)
        reading = self.read_pose()
        # Only the stationary departure sampler can wait for another frame.
        # Never feed a stale initial sample into continuity or leg metrics.
        if waiting_at_start and (reading is None or
                                 not 0. <= time.monotonic() - reading.stamp <= DEPARTURE_MAX_AGE_S):
            return reading
        if reading is None:
            raise DriveError("OPS odometry unavailable or stale")
        previous = getattr(self, "last_reading", None)
        if previous is None:
            self.lateral.update(reading.pose, 0.0)
            self.last_reading = reading
        elif reading.stamp > previous.stamp:
            dt = reading.stamp - previous.stamp
            allowed = max(.07, 1.35*dt+.05) if getattr(self,"segment_client",None) else .07
            if check and (dt > 0.3 or distance(previous.pose, reading.pose) > allowed):
                raise DriveError("OPS odometry discontinuity")
            self.lateral.update(reading.pose, dt)
            self._leg_travel_m = getattr(self, "_leg_travel_m", 0.0) + distance(
                previous.pose, reading.pose
            )
            self.last_reading = reading
        max_vel = getattr(self, "_leg_max_vel", None)
        if max_vel is not None:
            max_vel[0] = max(max_vel[0], reading.velocity[0])
            max_vel[1] = max(max_vel[1], abs(reading.velocity[1]))
            max_vel[2] = max(max_vel[2], abs(reading.velocity[2]))
        field = getattr(self, "field", None)
        clearance = math.inf
        if field is not None:
            clearance = field.clearance(reading.pose)
            if clearance < getattr(self, "_leg_min_clearance", math.inf):
                self._leg_min_clearance = clearance
                self._leg_min_clearance_pose = reading.pose
        frames = getattr(self, '_fast_frames', None)
        if frames is not None and self._leg_phase == 'fault_stop':
            frames.append(dict(stamp=reading.stamp, pose=reading.pose, phase=self._leg_phase,
                               ops=reading.velocity, smooth=self._smoothed_cmd,
                               command=(0.0, 0.0, 0.0), clearance_mm=clearance * 1000))
        ref_poses = getattr(self, "_leg_ref_poses", ())
        cte_m = None
        heading_err_rad = None
        if len(ref_poses) >= 2:
            cte_m, heading_err_rad = signed_cross_track_error(reading.pose, ref_poses)
            if cte_m is not None:
                self._leg_max_abs_cte_m = max(
                    getattr(self, "_leg_max_abs_cte_m", 0.0), abs(cte_m)
                )
                if cte_m > 0.0:
                    self._leg_max_cte_left_m = max(
                        getattr(self, "_leg_max_cte_left_m", 0.0), cte_m
                    )
                else:
                    self._leg_max_cte_right_m = max(
                        getattr(self, "_leg_max_cte_right_m", 0.0), -cte_m
                    )
        callback = getattr(self, "_sample_callback", None)
        if callback is not None:
            nav_cmd = getattr(self, "nav_command", None)
            nav_vel = nav_cmd[1:] if nav_cmd is not None else (0.0, 0.0, 0.0)
            callback(
                stage=getattr(self, "_leg_stage", ""),
                phase=getattr(self, "_leg_phase", "idle"),
                pose=reading.pose,
                velocity=reading.velocity,
                command=getattr(self, "_last_cmd", (0.0, 0.0, 0.0)),
                clearance_m=clearance,
                nav_command=nav_vel,
                smoothed_command=getattr(self, "_smoothed_cmd", (0.0, 0.0, 0.0)),
                cte_m=cte_m,
                heading_err_rad=heading_err_rad,
            )
        if check and field is not None and self.controller_mode == "ops" and clearance < SWEEP_MARGIN:
            # While holding zero, the departure window checks both the
            # measured footprint and the braking sweep on every sample.
            if waiting_at_start and self._motion_stopped(reading):
                return reading
            if getattr(self,"segment_client",None) and clearance >= self._departure_margin(reading):
                return reading
            raise ReplanNeeded("OPS chassis clearance below the planned 4 mm margin")
        return reading

    def set_sample_callback(self, callback):
        self._sample_callback = callback

    def _begin_leg_metrics(self, stage, ref_poses=()):
        self._leg_stage = stage
        self._leg_phase = "idle"
        self._leg_min_clearance = math.inf
        self._leg_min_clearance_pose = None
        self._leg_max_vel = [0.0, 0.0, 0.0]
        self._leg_travel_m = 0.0
        self._last_cmd = (0.0, 0.0, 0.0)
        self._leg_ref_poses = tuple(ref_poses)
        self._leg_max_abs_cte_m = 0.0
        self._leg_max_cte_left_m = 0.0
        self._leg_max_cte_right_m = 0.0
        self._last_nav_stamp = None
        self._mppi_cmd_count = 0
        self._mppi_dt_sum_ms = 0.0
        self._mppi_dt_max_ms = 0.0
        self._mppi_over_80ms = 0
        self._mppi_stale_count = 0

    def _build_leg_metrics(
        self, *, target, final_pose, duration_s, phase_s, attempts, track_count
    ):
        clr_pose = getattr(self, "_leg_min_clearance_pose", None)
        clr_m = getattr(self, "_leg_min_clearance", math.inf)
        max_vel = getattr(self, "_leg_max_vel", [0.0, 0.0, 0.0])
        ref_poses = getattr(self, "_leg_ref_poses", ())
        has_ref = len(ref_poses) >= 2
        frames = int(getattr(self, "_mppi_cmd_count", 0))
        dt_sum = float(getattr(self, "_mppi_dt_sum_ms", 0.0))
        dt_max = float(getattr(self, "_mppi_dt_max_ms", 0.0))
        return {
            "duration_s": round(float(duration_s), 3),
            "phase_s": {key: round(float(val), 3) for key, val in phase_s.items()},
            "final_pose": (
                None
                if final_pose is None
                else {
                    "x": round(float(final_pose.x), 4),
                    "y": round(float(final_pose.y), 4),
                    "yaw_deg": round(math.degrees(wrap(final_pose.yaw)), 2),
                }
            ),
            "xy_err_mm": (
                None if final_pose is None else round(distance(final_pose, target) * 1000.0, 2)
            ),
            "yaw_err_deg": (
                None
                if final_pose is None
                else round(abs(math.degrees(wrap(final_pose.yaw - target.yaw))), 2)
            ),
            "min_clearance_mm": round(clr_m * 1000.0, 1) if math.isfinite(clr_m) else None,
            "min_clearance_pose": (
                None
                if clr_pose is None
                else {
                    "x": round(float(clr_pose.x), 4),
                    "y": round(float(clr_pose.y), 4),
                    "yaw_deg": round(math.degrees(wrap(clr_pose.yaw)), 2),
                }
            ),
            "max_abs_cte_mm": (
                round(float(getattr(self, "_leg_max_abs_cte_m", 0.0)) * 1000.0, 1)
                if has_ref
                else None
            ),
            "max_cte_left_mm": (
                round(float(getattr(self, "_leg_max_cte_left_m", 0.0)) * 1000.0, 1)
                if has_ref
                else None
            ),
            "max_cte_right_mm": (
                round(float(getattr(self, "_leg_max_cte_right_m", 0.0)) * 1000.0, 1)
                if has_ref
                else None
            ),
            "mppi_timing": {
                "frames": frames,
                "avg_dt_ms": round(dt_sum / frames, 1) if frames > 0 else None,
                "max_dt_ms": round(dt_max, 1) if frames > 0 else None,
                "over_80ms_count": int(getattr(self, "_mppi_over_80ms", 0)),
                "stale_count": int(getattr(self, "_mppi_stale_count", 0)),
            },
            "max_vx_m_s": round(max_vel[0], 3),
            "max_abs_vy_m_s": round(max_vel[1], 3),
            "max_abs_wz_rad_s": round(max_vel[2], 3),
            "actual_travel_m": round(float(getattr(self, "_leg_travel_m", 0.0)), 3),
            "attempts": int(attempts),
            "track_count": int(track_count),
            "planned_poses": downsample_poses(ref_poses),
        }

    def _publish_stop(self):
        self._last_cmd = (0.0, 0.0, 0.0)
        self.output.publish(Twist())

    @staticmethod
    def _at_pose(pose, target, xy_tolerance, yaw_tolerance):
        return (
            distance(pose, target) <= xy_tolerance
            and abs(wrap(pose.yaw - target.yaw)) <= yaw_tolerance
        )

    @staticmethod
    def _motion_stopped(reading):
        return (
            math.hypot(*reading.velocity[:2]) <= 0.009
            and abs(reading.velocity[2]) <= 0.045
        )

    def _stopped(self):
        """Keep Nav2 output closed until fresh odometry confirms a full stop."""
        deadline = time.monotonic() + 2.0
        start = None
        while rclpy.ok() and time.monotonic() < deadline:
            self._publish_stop()
            try:
                reading = self._read(check=False)
            except DriveError:
                start = None
                time.sleep(0.02)
                continue
            vx, vy, wz = reading.velocity
            smooth_stopped = True
            if self.controller_mode == "ops" and not getattr(self, "segment_client", None):
                stamp = getattr(self, "_smoothed_cmd_stamp", None)
                command = getattr(self, "_smoothed_cmd", (0.0, 0.0, 0.0))
                smooth_stopped = (
                    stamp is not None and time.monotonic() - stamp <= 0.20
                    and math.hypot(*command[:2]) <= 0.009 and abs(command[2]) <= 0.045
                )
                confirmed = getattr(self, "_confirmed_stop", None)
                if (
                    self.settled and confirmed is not None
                    and 0.0 <= reading.stamp - confirmed.stamp <= 0.10
                    and 0.0 <= time.monotonic() - reading.stamp <= 0.10
                    and self._motion_stopped(reading) and smooth_stopped
                    and distance(confirmed.pose, reading.pose) <= 0.002
                    and abs(wrap(reading.pose.yaw - confirmed.pose.yaw)) <= math.radians(0.5)
                ):
                    return True
            if getattr(self, 'segment_client', None):
                # DONE requires the F429 quiet window plus motor bus confirmation.
                # A subsequent leg must recheck fresh OPS and the previous stop;
                # upload additionally requires safe_stopped on the serial bridge.
                if not 0. <= time.monotonic()-reading.stamp <= .20:
                    start = None
                    time.sleep(.02)
                    continue
                prior = getattr(self, '_confirmed_stop', None)
                if self._motion_stopped(reading) and (
                        self._leg_phase == 'f429_settle' or
                        (self.settled and prior is not None and reading.stamp >= prior.stamp
                         and distance(prior.pose, reading.pose) <= .002
                         and abs(wrap(prior.pose.yaw-reading.pose.yaw)) <= math.radians(.5))):
                    self.settled = True
                    self._confirmed_stop = reading
                    return True
            if math.hypot(vx, vy) > 0.009 or abs(wz) > 0.045 or not smooth_stopped:
                start = None
            elif start is None or (
                distance(start.pose, reading.pose) > 0.002
                or abs(wrap(reading.pose.yaw - start.pose.yaw)) > math.radians(0.5)
            ):
                start = reading
            elif reading.stamp - start.stamp >= 0.20:
                self.settled = True
                self._confirmed_stop = reading
                return True
            time.sleep(0.02)
        return False

    def _wait(self, future, seconds, check=True):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            if check and self._reason():
                return False
            time.sleep(0.02)
        return future.done()

    @staticmethod
    def _cancel_late(future):
        handle = future.result()
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()

    def _goal_handle(self, client, goal, feedback=None, *, check=True):
        future = client.send_goal_async(goal, feedback_callback=feedback)
        if not self._wait(future, 2.0, check=check):
            if client is self.follow:
                # A delayed acceptance could still occupy the controller.
                self.unconfirmed_goal = True
            future.add_done_callback(self._cancel_late)
            raise DriveError((self._reason() if check else "") or "Nav2 goal submission timed out")
        handle = future.result()
        if handle is None or not handle.accepted:
            raise DriveError("Nav2 rejected the goal")
        return handle

    def _map(self):
        if not self.costmap.wait_for_service(timeout_sec=1.5):
            raise DriveError("global costmap service unavailable")
        request = self.costmap.call_async(GetCostmap.Request())
        if not self._wait(request, 2.0, check=False):
            raise DriveError("global costmap request timed out")
        grid = request.result().map
        if grid.header.frame_id != self.frame:
            raise DriveError("global costmap has an unexpected frame")
        md = grid.metadata
        origin = Pose(md.origin.position.x, md.origin.position.y, yaw(md.origin.orientation))
        if getattr(self, "layout", None) is not None:
            from .field_layout import LiveFieldCache
            if getattr(self, "_live_field", None) is None:
                self._live_field = LiveFieldCache()
            try:
                return self._live_field.resolve(self.layout, self.half_extents, grid, origin,
                    ops_mount_yaw_deg=getattr(self, "ops_mount_yaw_deg", 0.))
            except (TypeError, OverflowError, ValueError) as exc:
                raise DriveError(str(exc)) from exc
        self._live_field = None
        return Field(grid.data, md.size_x, md.size_y, md.resolution, origin, self.half_extents,
                     ops_mount_yaw_deg=getattr(self, "ops_mount_yaw_deg", 0.))

    def _read_footprint(self):
        extents = []
        for client in self.footprint_clients:
            if not client.wait_for_service(timeout_sec=1.5):
                raise DriveError("Nav2 footprint parameters unavailable")
            request = GetParameters.Request(names=["footprint", "footprint_padding"])
            future = client.call_async(request)
            if not self._wait(future, 2.0, check=False):
                raise DriveError("Nav2 footprint query timed out")
            raw, padding = future.result().values
            try:
                corners = tuple(tuple(float(n) for n in point)
                                for point in ast.literal_eval(raw.string_value))
                hx, hy = abs(corners[0][0]), abs(corners[0][1])
                expected = {(i * hx, j * hy) for i in (-1, 1) for j in (-1, 1)}
                pad = padding.double_value
                if len(corners) != 4 or set(corners) != expected or not (
                    0 < hx < 0.5 and 0 < hy < 0.5 and 0 <= pad < 0.1
                ):
                    raise ValueError("expected a centred, rectangular footprint")
                extents.append((hx + pad, hy + pad))
            except (SyntaxError, ValueError, TypeError, IndexError) as exc:
                raise DriveError(f"invalid Nav2 footprint: {exc}") from exc
        if extents[0] != extents[1]:
            raise DriveError("local and global Nav2 footprints disagree")
        if self.centered_stage("RAW_PICK_1"):
            measured = getattr(self, "ops_transport_size", ())
            if len(measured) != 2 or not all(math.isfinite(v) and 0.0 < v < 1.0 for v in measured):
                raise DriveError("Configure measured OPS transport length and width before enabling arcs")
            if any(size > 2.0 * half + 1e-6 for size, half in zip(measured, extents[0])):
                raise DriveError("Nav2 footprint does not cover the measured OPS transport dimensions")
        return extents[0]

    def nominal_field(self, grid, *, layout=None):
        if grid.header.frame_id != self.frame:
            raise DriveError("static map has an unexpected frame")
        info = grid.info
        origin = Pose(info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation))
        selected = layout if layout is not None else getattr(self, "layout", None)
        if selected is not None:
            from .field_layout import dynamic_field
            return dynamic_field(selected, self._read_footprint(), nominal=True,
                ops_mount_yaw_deg=getattr(self, "ops_mount_yaw_deg", 0.), incoming=(
                grid.data, info.width, info.height, info.resolution, origin))
        cells = bytes(254 if value < 0 or value >= 65 else 0 for value in grid.data)
        return Field(cells, info.width, info.height, info.resolution, origin, self._read_footprint(),
                     ops_mount_yaw_deg=getattr(self, "ops_mount_yaw_deg", 0.))

    def prepare(self):
        if self.unconfirmed_goal:
            raise DriveError("previous FollowPath did not acknowledge stop; restart navigation")
        self.half_extents = self._read_footprint()
        self.last_reading = None
        self.lateral = LateralTravel()
        self.goal_yaw = pivot_controller() if self.controller_mode == "ops" else GoalYawController()
        self.goal_yaw.reset(0.0)
        self.settled = False
        self.replans = 0
        self.slowed_for_clearance = 0
        self.last_leg_metrics = None
        self._begin_leg_metrics("")

    def snapshot(self):
        self._sweep_cache = {}
        # Never leave a previous obstacle map active after a failed refresh.
        self.field = None
        self.field = self._map()
        return self.field

    def plan_leg(
        self, field, start, goal, *, recover=False, spent_lateral=0.0, check=False,
        round_turns=True, round_start=False, stage="",
    ):
        if abs(field.resolution - LATTICE_RESOLUTION) > 1e-6:
            raise DriveError("Omni Lattice needs a 5 mm global costmap")
        if getattr(self, 'ops_fast_route', False):
            try:
                return plan_fast(self.network, field, start, goal, stage, self.ops_qr_reverse_speed,
                                 f429=getattr(self, 'segment_client', None) is not None,
                                 speed_scale=getattr(self, 'f429_speed_scale', .75))
            except ValueError as exc:
                if getattr(self, 'segment_client', None) or stage in ('QR_SCAN', 'RETURN_TO_START'):
                    raise DriveError(f'{stage}: {exc}') from exc
                self.node.get_logger().warn(f'{stage}: {exc}; checking original Smac route')
        if not self.planner.wait_for_server(timeout_sec=1.5):
            raise DriveError("Smac Lattice action unavailable")
        error = "station access or departure does not fit"
        for departure, approach in self.network.access_points(
            field, start, goal, recover=recover, spent_lateral=spent_lateral
        ):
            lattice_departure = departure
            if recover:
                # A stopped robot may have a heading between the 45-degree bins.
                step = math.pi / 4
                lattice_departure = Pose(departure.x, departure.y, round(departure.yaw / step) * step)
                if not field.permits(departure, lattice_departure):
                    continue
            request = ComputePathToPose.Goal(
                start=self._pose_msg(lattice_departure),
                goal=self._pose_msg(approach),
                use_start=True,
                planner_id="GridBased",
            )
            handle = self._goal_handle(self.planner, request, check=check)
            future = handle.get_result_async()
            if not self._wait(future, 4.0, check=check):
                handle.cancel_goal_async()
                raise DriveError((self._reason() if check else "") or "Smac Lattice timed out")
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                error = "Smac Lattice found no safe route"
                continue
            path = result.result.path
            if path.header.frame_id != self.frame:
                raise DriveError("Smac Lattice returned a path in the wrong frame")
            points = [
                Pose(p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation))
                for p in path.poses
            ]
            centered = getattr(self, "ops_center_arcs", False) and self.centered_stage(stage)
            try:
                axes = self.network.center_axes(field) if centered else None
                leg = checked_leg(
                    field, start, departure, approach, goal, points,
                    radius=(min(0.24, self.network.corner_radius) if centered else
                            self.network.corner_radius
                            if round_turns and self.controller_mode != "ops" else 0.0),
                    lattice_departure=lattice_departure,
                    round_start=round_start and self.controller_mode == "profile",
                    **({"center_axes": axes} if centered else {}),
                )
                self.node.get_logger().info(
                    f"planned leg tracks={len(leg.tracks)} "
                    + " ".join(
                        (
                            f"[{i}:{len(track.poses)}"
                            f" yaw={math.degrees(wrap(track.poses[-1].yaw - track.poses[0].yaw)):.1f}"
                            f" next={math.degrees(wrap(leg.tracks[i + 1].poses[0].yaw - track.poses[-1].yaw)):.1f}]"
                            if i + 1 < len(leg.tracks)
                            else f"[{i}:{len(track.poses)}]"
                        )
                        for i, track in enumerate(leg.tracks)
                    )
                )
                return leg
            except ValueError as exc:
                error = str(exc)
        raise DriveError(error)

    def checkpoint_reached(self):
        # A completed stop at a station ends one alignment manoeuvre.
        # Keep the budget through intermediate stops and retries.
        self.lateral.continuous = self.lateral.forward = 0.0
        self._reset_pose_sample()

    def _reset_pose_sample(self):
        self.last_reading = self.lateral.previous = None
        self._station_velocity = None
        self._station_velocity_stamp = None

    def stop(self):
        if getattr(self, 'segment_client', None):
            self.segment_client.cancel()
        self._publish_stop()

    def _pose_msg(self, pose, stamp=None):
        message = PoseStamped()
        message.header.frame_id = self.frame
        if stamp is not None:
            message.header.stamp = stamp
        message.pose.position.x, message.pose.position.y = pose[:2]
        message.pose.orientation.z = math.sin(pose.yaw / 2)
        message.pose.orientation.w = math.cos(pose.yaw / 2)
        return message

    def path_message(self, poses):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.node.get_clock().now().to_msg()
        path.poses = [self._pose_msg(pose, path.header.stamp) for pose in poses]
        return path

    def _command(self, reading, values, recovery):
        if reason := self._reason():
            raise DriveError(reason)
        self._send_checked_velocity(values)

    def _send_checked_velocity(self, values):
        vx, vy, wz = values
        if not all(math.isfinite(v) for v in values):
            raise DriveError("invalid velocity")
        vy = max(-TRACK_VY, min(TRACK_VY, vy))
        # The complete reference track was checked once when planned. Runtime
        # only forwards the controller command to the velocity smoother.
        if any((vx, vy, wz)):
            self.settled = False
        self._last_cmd = (vx, vy, wz)
        self.output.publish(twist((vx, vy, wz)))

    def station_motion(self, read_pose, quiet, blocker):
        """Use the same costmap, ROS command path and feedback as OPS docking.

        The last high-speed leg's deadline/lateral accumulator no longer
        applies. The station executor owns a separate distance and time budget.
        """
        from .station_nudge import StationMotion
        if self.field is None or getattr(getattr(self, "segment_client", None), "_token", 0):
            raise DriveError("工位地图未准备或 F429 底盘段未释放")

        def publish(reading, values):
            if reason := blocker():
                raise DriveError(reason)
            if getattr(getattr(self, "segment_client", None), "_token", 0):
                raise DriveError("F429 正在执行导航段")
            self._send_checked_velocity(values)

        return StationMotion(self.field, read_pose, publish, self._publish_stop,
                             quiet, blocker, smoother=lambda: self._smoothed_history)

    def _can_dock(self, target):
        pose = self._read().pose
        _, side = in_body(target.x - pose.x, target.y - pose.y, pose.yaw)
        return abs(side) <= DOCK_LATERAL_LIMIT - 0.009

    def _pose_command(self, reading, target, *, max_vx, yaw_command):
        if self.controller_mode == "ops":
            if not all(math.isfinite(value) for value in (*reading.velocity, reading.stamp)):
                raise ValueError("non-finite OPS station velocity or stamp")
            stamp = getattr(self, "_station_velocity_stamp", None)
            if stamp is None or reading.stamp > stamp:
                measured = tuple(
                    max(-bound, min(bound, value))
                    for value, bound in zip(reading.velocity, (0.65, 0.20, 3.4))
                )
                previous = getattr(self, "_station_velocity", None)
                if previous is None or stamp is None:
                    self._station_velocity = measured
                else:
                    dt = min(0.10, reading.stamp - stamp)
                    alpha = dt / (LINE_SETTINGS.velocity_filter_s + dt)
                    self._station_velocity = tuple(
                        old + alpha * (new - old) for old, new in zip(previous, measured)
                    )
                self._station_velocity_stamp = reading.stamp
            pending = None
            if (abs(wrap(target.yaw - reading.pose.yaw)) <= math.radians(8.0)
                    and abs(reading.velocity[2]) <= 0.5):
                # The last diagonal backs up to a field boundary. Include the
                # entire delay budget on both axes before requesting more travel.
                returning = (getattr(self, '_leg_stage', '') == 'RETURN_TO_START'
                             and self._leg_ref_poses and target == self._leg_ref_poses[-1])
                pending = pending_translation(
                    getattr(self, "_smoothed_history", ()), reading.stamp,
                    lookback_s=BRAKE_DELAY if returning else LINE_SETTINGS.station_command_lookback_s,
                )
            return ops_pose_velocity(
                reading.pose, target, self._station_velocity, max_vx=max_vx,
                yaw_command=yaw_command, pending=pending,
            )
        return pose_velocity(reading.pose, target, max_vx=max_vx, yaw_command=yaw_command)

    def _dock(
        self, target, recovery, *, max_vx=0.30, coupled=False,
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        reading = self._read()
        initial = reading.pose
        _, side = in_body(target.x - initial.x, target.y - initial.y, initial.yaw)
        if abs(side) > DOCK_LATERAL_LIMIT - 0.009:
            raise ReplanNeeded(
                f"target ({target.x:.3f},{target.y:.3f}) needs "
                f"{abs(side) * 1000:.0f} mm lateral correction"
            )
        if (
            self._at_pose(initial, target, xy_tol, yaw_tol)
            and self._motion_stopped(reading)
            and self.controller_mode != "ops"
        ):
            self.settled = True
            return
        deadline = min(self.deadline, time.monotonic() + 14.0)
        self.goal_yaw.reset(target.yaw)
        while time.monotonic() < deadline:
            reading = self._read()
            yaw_command = self.goal_yaw.command(
                reading.pose.yaw, reading.velocity[2], reading.stamp
            )
            values = self._pose_command(
                reading, target, max_vx=max_vx, yaw_command=yaw_command
            )
            if coupled:
                vx, vy, wz = values
                delta = distance(reading.pose, target)
                angle = abs(wrap(target.yaw - reading.pose.yaw))
                speed = math.hypot(vx, vy)
                if speed > 1e-6 and abs(wz) > 1e-6:
                    rate = min(speed / delta, abs(wz) / angle)
                    ratio = rate * delta / speed
                    values = (vx * ratio, vy * ratio, math.copysign(rate * angle, wz))
            if values == (0.0, 0.0, 0.0) or (
                (xy_tol > FINAL_XY_TOL or yaw_tol > FINAL_YAW_TOL)
                and self._at_pose(reading.pose, target, xy_tol, yaw_tol)
            ):
                if (self.controller_mode != "ops" and self.settled and math.hypot(*reading.velocity[:2]) <= 0.009
                        and abs(reading.velocity[2]) <= 0.045):
                    return
                if not self._stopped():
                    raise DriveError("could not confirm chassis stopped after alignment")
                reading = self._read()
                if self._at_pose(reading.pose, target, xy_tol, yaw_tol):
                    return
            else:
                self._command(reading, values, recovery)
            time.sleep(0.02)
        raise DriveError("short approach or turn timed out")

    def _dock_sequence(
        self, targets, recovery, *, max_vx=0.30, staging_only=False,
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        """Move through staging poses without a stop between each pose."""
        targets = tuple(target for i, target in enumerate(targets)
                        if i == 0 or target != targets[i - 1])
        if not targets:
            return

        deadline = min(
            self.deadline,
            time.monotonic() + 14.0 + 4.0 * max(0, len(targets) - 1),
        )
        for index, target in enumerate(targets):
            final = (not staging_only) and (index + 1 == len(targets))
            if self.controller_mode == "ops" and not final:
                reading = self._read()
                if abs(wrap(target.yaw - reading.pose.yaw)) > STAGING_YAW_TOL:
                    self._align_ops_heading(target.yaw, recovery)
            self.goal_yaw.reset(target.yaw)
            while time.monotonic() < deadline:
                reading = self._read()
                _, side = in_body(
                    target.x - reading.pose.x,
                    target.y - reading.pose.y,
                    reading.pose.yaw,
                )
                if abs(side) > DOCK_LATERAL_LIMIT - 0.009:
                    raise ReplanNeeded(
                        f"target ({target.x:.3f},{target.y:.3f}) needs "
                        f"{abs(side) * 1000:.0f} mm lateral correction"
                    )
                if (
                    not final
                    and self._at_pose(
                        reading.pose, target, STAGING_XY_TOL, STAGING_YAW_TOL
                    )
                    and (not staging_only or abs(reading.velocity[2]) <= 0.35)
                    and (self.controller_mode != "ops" or self._motion_stopped(reading))
                ):
                    if staging_only and index + 1 == len(targets):
                        return
                    break

                yaw_err = abs(wrap(target.yaw - reading.pose.yaw))
                hold_yaw = (
                    yaw_err > math.radians(20.0)
                    and (
                        distance(reading.pose, target) > 0.045
                        or math.hypot(*reading.velocity[:2]) > 0.20
                    )
                )
                if hold_yaw:
                    self.goal_yaw.reset(target.yaw)
                    yaw_command = 0.0
                else:
                    yaw_command = self.goal_yaw.command(
                        reading.pose.yaw, reading.velocity[2], reading.stamp
                    )
                values = self._pose_command(
                    reading, target, max_vx=max_vx, yaw_command=yaw_command
                )
                reached_final = final and (
                    values == (0.0, 0.0, 0.0)
                    or (
                        (xy_tol > FINAL_XY_TOL or yaw_tol > FINAL_YAW_TOL)
                        and self._at_pose(reading.pose, target, xy_tol, yaw_tol)
                    )
                )
                if reached_final:
                    if self.controller_mode != "ops" and self._motion_stopped(reading):
                        self.settled = True
                        return
                    if not self._stopped():
                        raise DriveError(
                            "could not confirm chassis stopped after alignment"
                        )
                    reading = self._read()
                    if self._at_pose(
                        reading.pose, target, xy_tol, yaw_tol
                    ):
                        self.settled = True
                        return
                    continue
                self._command(reading, values, recovery)
                time.sleep(0.02)
        raise DriveError("short approach or turn timed out")

    def _approach_track(self, target, recovery):
        """Reach a nearby path start and hand its momentum to TrackProfile."""
        initial = self._read().pose
        _, side = in_body(target.x - initial.x, target.y - initial.y, initial.yaw)
        if abs(side) > DOCK_LATERAL_LIMIT - 0.009:
            raise ReplanNeeded(
                f"track start ({target.x:.3f},{target.y:.3f}) needs "
                f"{abs(side) * 1000:.0f} mm lateral correction"
            )
        deadline = min(self.deadline, time.monotonic() + 4.0)
        self.goal_yaw.reset(target.yaw)
        while time.monotonic() < deadline:
            reading = self._read()
            if self._at_pose(reading.pose, target, 0.008, math.radians(0.5)):
                return
            yaw_command = self.goal_yaw.command(
                reading.pose.yaw, reading.velocity[2], reading.stamp
            )
            values = pose_velocity(
                reading.pose, target, max_vx=0.08, yaw_command=yaw_command
            )
            if values == (0.0, 0.0, 0.0):
                return
            self._command(reading, values, recovery)
            time.sleep(0.02)
        raise DriveError("track-start approach timed out")

    def _follow_track(self, track, recovery, *, stop_at_end=True):
        path = self.path_message(track.poses)
        if self.profile_tracking:
            self.path_pub.publish(path)
            self._reset_pose_sample()
            profile = TrackProfile(track.poses, departure=track.departure)
            departure_guard_cleared = track.departure is None
            try:
                while True:
                    reading = self._read()
                    command = profile.command(reading.pose, reading.velocity[0])
                    if command is None:
                        break
                    if not departure_guard_cleared and profile.progress >= profile.shift_length:
                        # The preplanned inward blend is footprint-checked as
                        # one safe manoeuvre. Count the following arc against
                        # a fresh lateral budget so corrections cannot make
                        # the expected 55 mm transition abort the mission.
                        self.lateral.continuous = self.lateral.forward = 0.0
                        departure_guard_cleared = True
                    self._command(reading, command, recovery)
                    time.sleep(0.02)
            finally:
                if stop_at_end and not self._stopped():
                    raise DriveError("OPS did not confirm stop at the end of the track")
            return
        self._follow_path(track.poses, recovery)

    def _follow_path(self, poses, recovery, *, stop_at_end=True):
        path = self.path_message(poses)
        if not self.follow.wait_for_server(timeout_sec=1.5):
            raise DriveError("FollowPath action unavailable")
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "general_goal_checker"
        self.nav_command = None
        handle = self._goal_handle(self.follow, goal, self.feedback)
        self.path_pub.publish(path)
        result = handle.get_result_async()
        # The previous stage confirmed a stop and the forwarding gate stayed
        # closed while DDS negotiated the goal. Rebase the sample interval.
        self._reset_pose_sample()
        started = time.monotonic()
        got_nav = False
        try:
            while not result.done():
                reading = self._read()
                command = self.nav_command
                if command is not None and time.monotonic() - command[0] <= 0.20:
                    got_nav = True
                    self._command(reading, command[1:], recovery)
                else:
                    if got_nav and command is not None:
                        self._mppi_stale_count = getattr(self, "_mppi_stale_count", 0) + 1
                    self._publish_stop()
                    if time.monotonic() - started > 1.5:
                        raise DriveError("MPPI stopped publishing velocity")
                time.sleep(0.02)
        finally:
            outcome = result.result() if result.done() else None
            succeeded = (
                outcome is not None
                and outcome.status == GoalStatus.STATUS_SUCCEEDED
            )
            if not result.done():
                self._publish_stop()
                handle.cancel_goal_async()
                if not self._wait(result, 2.0, check=False):
                    self.unconfirmed_goal = True
            if stop_at_end or not succeeded:
                self._publish_stop()
                stopped = self._stopped()
                if self.unconfirmed_goal:
                    raise DriveError("FollowPath stop could not be confirmed")
                if not stopped:
                    reason = self.stop_reason()
                    raise DriveError(f"{reason}; chassis stop not confirmed" if reason
                                     else "chassis stop could not be confirmed")
            elif self.unconfirmed_goal:
                raise DriveError("FollowPath stop could not be confirmed")
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise DriveError(f"FollowPath failed: status={result.result().status}")

    def _align_heading(self, target_yaw, recovery, *, tol_rad=math.radians(5.5)):
        """Fast in-place pivot before handing a corridor track to MPPI."""
        reading = self._read()
        if abs(wrap(target_yaw - reading.pose.yaw)) <= tol_rad and abs(reading.velocity[2]) <= 0.35:
            return
        anchor = reading.pose
        target = Pose(anchor.x, anchor.y, target_yaw)
        deadline = min(self.deadline, time.monotonic() + 8.0)
        self.goal_yaw.reset(target_yaw)
        while time.monotonic() < deadline:
            reading = self._read()
            if abs(wrap(target_yaw - reading.pose.yaw)) <= tol_rad and abs(reading.velocity[2]) <= 0.35:
                self._publish_stop()
                return
            yaw_command = self.goal_yaw.command(
                reading.pose.yaw, reading.velocity[2], reading.stamp
            )
            values = pose_velocity(
                reading.pose, target, max_vx=0.30, yaw_command=yaw_command
            )
            self._command(reading, values, recovery)
            time.sleep(0.02)
        raise DriveError("heading alignment timed out")

    def _align_ops_heading(self, target_yaw, recovery, *, corridor_pivot=False):
        """Finish braking and recheck OPS heading before allowing translation."""
        if not self._stopped():
            raise DriveError("could not confirm stop before OPS pivot")
        reading = self._read()
        anchor = reading.pose
        target = Pose(anchor.x, anchor.y, target_yaw)
        if corridor_pivot and not self.field.permits(anchor, target, 0.025):
            raise CorridorStop(f"{self._leg_stage}: actual stopped turn lacks 25 mm clearance")
        if not self.field.permits(anchor, target):
            raise ReplanNeeded("actual OPS pivot does not have chassis clearance")
        if (abs(wrap(target_yaw - anchor.yaw)) <= math.radians(0.8)
                and self._motion_stopped(reading)):
            return
        controller = pivot_controller()
        controller.reset(target_yaw)
        deadline = min(self.deadline, time.monotonic() + 8.0)
        while time.monotonic() < deadline:
            reading = self._read()
            if (abs(wrap(target_yaw - reading.pose.yaw)) <= math.radians(0.8)
                    and abs(reading.velocity[2]) <= 0.045):
                if not self._stopped():
                    raise DriveError("could not confirm stop after OPS pivot")
                reading = self._read()
                if (abs(wrap(target_yaw - reading.pose.yaw)) <= math.radians(0.8)
                        and self._motion_stopped(reading)):
                    return
                controller.reset(target_yaw)
            angular = controller.command(reading.pose.yaw, reading.velocity[2], reading.stamp)
            values = 0.0, 0.0, angular
            if corridor_pivot:
                values = 0.0, 0.0, max(-0.60, min(0.60, angular))
                self._guard_corridor_command(reading, values, arc=True)
            self._command(reading, values, recovery)
            time.sleep(0.02)
        raise DriveError("OPS heading alignment timed out")

    def _guard_corridor_command(self, reading, values, *, arc=False):
        now = time.monotonic()
        if not 0.0 <= now - reading.stamp <= 0.12:
            raise CorridorStop(f"{self._leg_stage}: OPS sample is stale in corridor")
        history = self._smoothed_history
        if not history or not 0.0 <= now - history[-1][0] <= 0.15:
            raise CorridorStop(f"{self._leg_stage}: velocity smoother feedback is stale in corridor")
        # Smoothed/commanded lateral velocity precedes the body gain.
        def wire_bound(v):
            return (v[0], 1.45 * v[1], v[2])

        sources = (reading.velocity, wire_bound(history[-1][1]), wire_bound(values))
        margins = [stopping_clearance(self.field, reading.pose, source) for source in sources]
        minimum = min(margins)
        margin = ARC_CLEARANCE if arc else SWEEP_MARGIN
        frames = getattr(self, '_fast_frames', None)
        if frames is not None:
            frames.append(dict(stamp=reading.stamp, pose=reading.pose, phase=self._leg_phase,
                               ops=reading.velocity, smooth=history[-1][1], command=values,
                               margin_mm=margin * 1000, predicted_mm=[round(value * 1000, 2)
                               if math.isfinite(value) else None for value in margins]))
            frames[-1].update(getattr(self, '_tracking_metrics', {}))
            feedback = getattr(self, 'wheel_feedback', None)
            if feedback:
                frames[-1].update(feedback[1], wheel_age_s=round(now - feedback[0], 4))
        if minimum < margin - 1e-6:
            self._publish_stop()
            raise CorridorStop(f"{self._leg_stage}: braking clearance {minimum * 1000:.1f} mm below {margin * 1000:.0f} mm")

    def _read_corridor(self, *, waiting_at_start=False):
        try:
            if waiting_at_start:
                return self._read(waiting_at_start=True)
            return self._read()
        except DriveError as exc:
            self._publish_stop()
            raise CorridorStop(f"{self._leg_stage}: {exc}") from exc

    def _recenter_track(self, reference, recovery):
        """Stop first, then make one low-speed lateral move checked at fixed yaw."""
        self._publish_stop()
        if not self._stopped():
            raise CorridorStop(f"{self._leg_stage}: could not confirm stop after 25 mm cross-track error")
        reading = self._read_corridor()
        _, side = in_body(reference.x - reading.pose.x, reference.y - reading.pose.y, reference.yaw)
        target = Pose(reading.pose.x - math.sin(reference.yaw) * side,
                      reading.pose.y + math.cos(reference.yaw) * side, reading.pose.yaw)
        if abs(side) > 0.05 or not self.field.permits(reading.pose, target, ARC_CLEARANCE):
            raise CorridorStop(f"{self._leg_stage}: no safe low-speed path back to corridor center")
        for _ in range(180):
            reading = self._read_corridor()
            if distance(reading.pose, target) <= 0.004:
                if self._stopped() and distance(self._read_corridor().pose, target) <= 0.008:
                    return
                break
            vx, vy = in_body(target.x - reading.pose.x, target.y - reading.pose.y, reading.pose.yaw)
            scale = min(2.0, 0.018 / math.hypot(vx, vy))
            values = vx * scale, vy * scale, 0.0
            self._guard_corridor_command(reading, values, arc=True)
            self._command(reading, values, recovery)
            time.sleep(0.02)
        raise CorridorStop(f"{self._leg_stage}: low-speed corridor recentering did not settle")

    def _follow_ops_line(self, poses, recovery, *, centered=False):
        controller = OpsLineController(poses)
        entry = LaneEntry()
        read = self._read_corridor if centered else self._read
        reading = read()
        if not self.field.permits(reading.pose, poses[-1]):
            raise ReplanNeeded("actual OPS straight does not have chassis clearance")
        self.path_pub.publish(self.path_message(poses))
        self._reset_pose_sample()
        recentered = False
        while True:
            reading = read()
            if (self._at_pose(reading.pose, poses[-1], FINAL_XY_TOL, math.radians(0.8))
                    and math.hypot(*reading.velocity[:2]) <= LINE_SETTINGS.arrival_speed_m_s):
                if not self._stopped():
                    raise DriveError("could not confirm stop after OPS straight")
                reading = read()
                if (self._at_pose(reading.pose, poses[-1], FINAL_XY_TOL, math.radians(0.8))
                        and self._motion_stopped(reading)):
                    return
            values = controller.command(
                reading.pose, reading.velocity, reading.stamp, command_history=self._smoothed_history,
            )
            ready = entry.ready(0, poses[0], reading.pose, reading.velocity, reading.stamp)
            angle = reading.pose.yaw - poses[0].yaw
            along, lateral = in_body(*values[:2], -angle)
            if centered:
                if abs(entry.offset) >= STOP_CTE:
                    if recentered:
                        raise CorridorStop(f"{self._leg_stage}: repeated 25 mm cross-track error")
                    self._recenter_track(poses[0], recovery)
                    recentered = True
                    controller = OpsLineController(poses)
                    entry = LaneEntry()
                    continue
                remaining, _ = in_body(poses[-1].x - reading.pose.x, poses[-1].y - reading.pose.y, poses[0].yaw)
                along = min(along, CENTER_STRAIGHT_SPEED, approach_speed(remaining)) * center_speed_scale(entry.offset)
            if not ready:
                if abs(entry.offset) >= STOP_CTE:
                    raise CorridorStop(f"{self._leg_stage}: cannot enter lane with 25 mm offset")
                cap = .06 * center_speed_scale(entry.offset)
                along = max(-cap, min(cap, along))
            if centered or not ready:
                # Limit travel in the lane frame while retaining lateral correction.
                vx, vy = in_body(along, lateral, angle)
                values = vx, vy, values[2]
                self._guard_corridor_command(reading, values)
            self._command(reading, values, recovery)
            time.sleep(0.02)

    def _follow_ops_arc(self, track, recovery):
        controller = OpsArcController(track)
        reading = self._read_corridor()
        if distance(reading.pose, track.poses[0]) > 0.06 or not self.field.permits(reading.pose, track.poses[0]):
            raise CorridorStop(f"{self._leg_stage}: actual arc approach cannot reach the checked start")
        self.path_pub.publish(self.path_message(track.poses))
        self._reset_pose_sample()
        recentered = False
        while True:
            reading = self._read_corridor()
            if (self._at_pose(reading.pose, track.poses[-1], FINAL_XY_TOL, math.radians(0.8))
                    and math.hypot(*reading.velocity[:2]) <= LINE_SETTINGS.arrival_speed_m_s):
                if not self._stopped():
                    raise CorridorStop(f"{self._leg_stage}: stop after arc track not confirmed")
                reading = self._read_corridor()
                if (self._at_pose(reading.pose, track.poses[-1], FINAL_XY_TOL, math.radians(0.8))
                        and self._motion_stopped(reading)):
                    return
            try:
                values, side, near_arc = controller.command(reading.pose, reading.velocity, reading.stamp)
            except ValueError as exc:
                raise CorridorStop(f"{self._leg_stage}: {exc}") from exc
            if abs(side) >= STOP_CTE:
                if recentered or near_arc:
                    raise CorridorStop(f"{self._leg_stage}: arc tracking exceeded 25 mm; stopped for inspection")
                self._recenter_track(controller.sample(controller.progress), recovery)
                recentered = True
                continue
            self._guard_corridor_command(reading, values, arc=near_arc)
            self._command(reading, values, recovery)
            time.sleep(0.02)

    def _departure_margin(self, reading, status=None):
        leg = getattr(self,"_segment_leg",None)
        if (leg is None or getattr(self,"_leg_stage","") != "QR_SCAN" or
                getattr(self,"_leg_phase","") not in ("f429_prepare","f429_zone","f429_line")):
            return SWEEP_MARGIN
        margin = leg.start_margin(reading.pose,reading.velocity)
        if status is not None:
            if status.index != 0 or status.progress > .030:
                return SWEEP_MARGIN
            pose = Pose(*status.pose)
            margin = max(margin,leg.start_margin(pose,status.velocity),
                         leg.start_margin(pose,status.command,command=True))
            c,s = math.cos(pose.yaw),math.sin(pose.yaw)
            x,y,_ = status.command
            side = 1 if leg.start.x < 1.2 else -1
            if min(side*(c*x-s*y),s*x+c*y)<-1e-6:
                return SWEEP_MARGIN
        # Once clearance opens up it cannot be spent again by reversing.
        best = getattr(self,"_start_clearance",0.)
        if self.field.clearance(reading.pose) < best-.00065:
            return SWEEP_MARGIN
        return margin

    def _stale_departure(self, reading):
        node = getattr(self, "node", None)
        if reading is None:
            # The normal running age gate may already have filtered this sample.
            reading = getattr(node, "_odometry", None)
        age = "unknown" if reading is None else f"{1000*(time.monotonic()-reading.stamp):.0f}"
        reason = getattr(node, "_odom_rejection", "") or "none"
        stats = getattr(node, "_odom_stats", None)
        extra = ""
        if stats is not None:
            info = stats.snapshot()
            extra = (f", odom_count={info['odom_count']}, odom_max_gap_ms={info['odom_max_gap_ms']}"
                     f", odom_last_rejection={info['odom_last_rejection']!r}")
        return CorridorStop(f"stale OPS at departure (age_ms={age}, _odom_rejection={reason}{extra})")

    def departure_pose(self, deadline=None):
        """Hold zero during initial planning or inside the bounded start window."""
        limit = time.monotonic() + DEPARTURE_WAIT_S
        if deadline is not None:
            limit = min(limit, deadline)
        waited = False
        while True:
            self._publish_stop()
            if deadline is None:
                # Before the leg is armed there is no leg deadline or tracker.
                if reason := self.stop_reason():
                    raise CorridorStop(reason)
                reading = self.read_pose()
            else:
                reading = self._read_corridor(waiting_at_start=True)
            now = time.monotonic()
            if now >= limit:
                raise self._stale_departure(reading)
            if reading is not None and 0. <= now - reading.stamp <= DEPARTURE_MAX_AGE_S:
                return reading, waited
            waited = True
            time.sleep(.02)

    def _wait_fast_start(self, leg):
        """Require fresh, stationary OPS poses. Only RK velocity mode owns the smoother."""
        began = time.monotonic()
        deadline = min(self.deadline, began + 2.)
        last_feedback = began
        start = previous = None
        minimum = math.inf
        while time.monotonic() < deadline:
            reading, waited = self.departure_pose(deadline)
            if waited:
                start = previous = None
            # Nav2 stops publishing after idle. The RK may still hold a full
            # history from before the last F429 power cycle. Only this
            # departure's callbacks can prove that zero commands are flowing.
            board = getattr(self, 'segment_client', None) is not None
            history = () if board else tuple(
                sample for sample in self._smoothed_history if sample[0] >= began)
            now = time.monotonic()
            if not 0. <= now - reading.stamp <= DEPARTURE_MAX_AGE_S:
                start = previous = None
                continue
            if not board and (not history or not 0. <= now - history[-1][0] <= .15):
                if now - last_feedback >= .40:
                    raise CorridorStop('起步未收到新的速度平滑器反馈，请检查 /cmd_vel')
                start = previous = None
                time.sleep(.02)
                continue
            last_feedback, smooth = (now, ()) if board else history[-1]
            clearance = stopping_clearance(self.field, reading.pose, reading.velocity, f429=board)
            minimum = min(minimum, clearance)
            if (clearance < self._departure_margin(reading) or not self._motion_stopped(reading) or any(smooth)
                    or (previous is not None and not 0. <= reading.stamp - previous <= .06)):
                start = None
            elif (start is None or distance(start.pose, reading.pose) > .002
                  or abs(wrap(start.pose.yaw - reading.pose.yaw)) > math.radians(.5)):
                start = reading
            elif (reading.stamp - start.stamp >= .20
                  and (board or FastTracker.rest_history_ready(history, reading.stamp))):
                leg.validate(self.field, reading.pose)
                if not board:
                    self._guard_corridor_command(reading, (0., 0., 0.))
                if getattr(self, "stop_reason", None) and (reason := self.stop_reason()):
                    raise CorridorStop(reason)
                # Checking the route can itself take longer than the age budget.
                now = time.monotonic()
                if now < deadline and 0. <= now - reading.stamp <= DEPARTURE_MAX_AGE_S:
                    return reading
                start = previous = None
                continue
            previous = reading.stamp
            time.sleep(.02)
        raise CorridorStop(f'起点未稳定，请检查摆放和 OPS 清零，最低预测净空 {minimum*1000:.2f} mm (unstable departure)')

    def _segment_final_ok(self, leg, final, xy_tol, yaw_tol):
        angle = min(yaw_tol, math.radians(.5))
        if (leg.f429 and leg.stage == 'RETURN_TO_START' and leg.parts
                and leg.parts[-1].kind in ('zone', 'reverse')):
            ref = _home_reference(leg.goal)
            endpoint = leg.parts[-1].points[-1]
            if self._at_pose(endpoint, ref, 1e-6, 1e-6):
                return (self._at_pose(final, ref, FINAL_XY_TOL, angle)
                        and self._at_pose(final, leg.goal, .006, angle)
                        and self.field.clearance(final) >= SWEEP_MARGIN)
        return self._at_pose(final, leg.goal, min(xy_tol, FINAL_XY_TOL), angle)

    def _check_home_sweep(self, reading, margins, frame):
        # Only the last entry of the return leg may wait for one more OPS
        # sample. Re-polling a board frame cannot turn stale data into a pass.
        clearance = self.field.clearance(reading.pose)
        frame['zone_static_mm'] = round(1000*clearance, 3)
        frame['zone_rk_glitch_filtered'] = False
        now = time.monotonic()
        prior = getattr(self, '_home_low', None)
        if (not all(math.isfinite(x) for x in (clearance, *margins))
                or min(clearance, *margins[1:]) < SWEEP_MARGIN):
            self._home_low = None
            return False
        if margins[0] >= SWEEP_MARGIN:
            self._home_low = None
            return True
        if clearance < .006 or min(margins[1:]) < .0045:
            return False
        if prior is None:
            self._home_low = (reading.stamp, now)
        elif reading.stamp != prior[0] or now - prior[1] >= .040 - 1e-9:
            return False
        frame['zone_rk_glitch_filtered'] = True
        return True

    def _monitor_segments(self, reading, status):
        if not 0 <= status.ops_age_ms <= 120 or not 0. <= time.monotonic()-reading.stamp <= .25:
            raise CorridorStop(f"F429 执行期间 OPS 反馈过期，板端 {status.ops_age_ms} ms，"
                               f"RK {(time.monotonic()-reading.stamp)*1000:.0f} ms")
        command = tuple(float(v) for v in status.command)
        self._last_cmd = command
        # The host can only veto motion. It does not trim the MCU request.
        # SEG_STATUS reports a logical body request before the motor mixer.
        # The electrical side factor is not another odometry gain.
        request = command
        leg = getattr(self, "_segment_leg", None)
        if leg is not None:
            part = leg.parts[status.index]
            if part.kind == "arc" and abs(wrap(part.points[-1].yaw-part.points[0].yaw))<1e-4:
                # Feed-forward components are issued for DIFFERENT actuation
                # instants. Project the path speed at this board sample. Both
                # measured braking sweeps remain independent vetoes.
                tangent, radius = part.arc_frame()
                angle = tangent + status.progress/radius - status.pose[2]
                speed = part.speed_at(status.progress)
                request = (speed*math.cos(angle),speed*math.sin(angle),command[2])
        # Each velocity must use the position from its own sample. Reusing an
        # older board speed at a newer OPS pose double counts braking travel.
        board_pose = Pose(*status.pose)
        cache = getattr(self,"_sweep_cache",{})
        samples = ((reading.pose,tuple(reading.velocity)),
                   (board_pose,tuple(status.velocity)), (board_pose,request))
        current = {}
        for key in samples:
            if key not in current:
                current[key] = cache[key] if key in cache else stopping_clearance(
                    self.field, key[0], key[1], f429=True)
        self._sweep_cache = current
        margins = [current[key] for key in samples]
        limit = ARC_CLEARANCE if self._leg_phase == 'f429_arc' else SWEEP_MARGIN
        if self._leg_phase == "f429_zone" or (self._leg_phase == "f429_line" and
                getattr(leg, "stage", None) == "QR_SCAN" and status.index == 0):
            limit = self._departure_margin(reading,status)
            self._start_clearance = max(getattr(self,"_start_clearance",0.),
                                        self.field.clearance(reading.pose))
        frame = dict(stamp=reading.stamp, phase=self._leg_phase, part=status.index,
                     rk_age_ms=round((time.monotonic()-reading.stamp)*1000,2),
                     token=status.token, tick_ms=status.tick_ms, progress=status.progress,
                     cte_mm=1000*status.cross_track, heading_error_rad=status.heading_error,
                     predicted_cte_mm=1000*status.predicted_cross, ops_age_ms=status.ops_age_ms,
                     board_sample_ms=(int(status.tick_ms)-int(status.ops_age_ms)) & 0xffffffff,
                     board_vx_minus_ops=round(status.velocity[0]-reading.velocity[0],5),
                     ops_vx_minus_cmd=round(reading.velocity[0]-command[0],5),
                     board_velocity=[float(v) for v in status.velocity],
                     speed_limits=[name for bit,name in enumerate((
                         'cross_track','heading','braking','lane_entry','wheel_speed','axis'))
                         if status.limit_flags & (1<<bit)],
                     pose=reading.pose, ops=reading.velocity, board_pose=[float(v) for v in status.pose],
                     command=command, predicted_mm=[round(v*1000,2) if math.isfinite(v)
                                                    else None for v in margins],
                     margin_mm=1000*limit)
        feedback = getattr(self,'wheel_feedback',None)
        if feedback:
            frame.update(feedback[1], wheel_age_s=round(time.monotonic()-feedback[0],4))
        home_entry = (leg is not None and getattr(leg, 'stage', None) == 'RETURN_TO_START'
                      and (self._leg_phase, part.kind) in (('f429_zone', 'zone'), ('f429_reverse', 'reverse'))
                      and status.index == len(leg.parts)-1)
        # Do not stack two independent single-frame exceptions at home.
        if (not home_entry and leg is not None and part.kind in ('line', 'reverse')
                and math.isfinite(margins[0]) and margins[0] < limit - 1e-6
                and min(margins[1:]) >= limit and self._fast_frames):
            vx = WheelProgress.isolated_vx_spike(frame, self._fast_frames[-1], part.peak)
            if vx is not None:
                # Preserve the RK pose, lateral and angular rates, as well as
                # both independent F429 vetoes. Recheck the full straight
                # speed envelope and the board speed at this newer position.
                bounded = (vx, *reading.velocity[1:])
                margins[0] = stopping_clearance(
                    self.field, reading.pose, bounded, tuple(status.velocity), f429=True)
                frame['rk_spike'] = True
                frame['rk_sweep_vx'] = vx
                frame['effective_predicted_mm'] = [round(v*1000, 2) for v in margins]
        self._fast_frames.append(frame)
        if home_entry:
            if not self._check_home_sweep(reading, margins, frame):
                low = min(*margins, self.field.clearance(reading.pose))
                raise CorridorStop(f'F429 刹停预测净空 {1000*low:.2f} mm 不足')
        elif min(margins) < limit-1e-6:
            raise CorridorStop(f'F429 刹停预测净空 {1000*min(margins):.1f} mm 不足')
        check = self._wheel_progress.update(
            self._leg_phase, status.index, command, reading, feedback)
        if check:
            frame['wheel_progress'] = check
            if check['inconsistent']:
                raise CorridorStop('OPS 斜向位移与四轮反馈持续不符，请检查定位轮和打滑')

    def _run_segment_leg(self, leg, timeout, xy_tol, yaw_tol):
        client = self.segment_client
        started = previous = time.monotonic()
        self.deadline = started + timeout
        self._begin_leg_metrics(leg.stage, leg.poses())
        self._reset_pose_sample()
        self._fast_frames = []
        self._leg_phase = 'f429_prepare'
        self._segment_leg = leg
        self._home_low = None
        self._sweep_cache = {}
        self._start_clearance = 0.
        self._wheel_progress = WheelProgress()
        self._last_cmd = (0., 0., 0.)
        self.last_leg_metrics = None
        final, phases, error = None, {}, ''
        try:
            self.path_pub.publish(self.path_message(leg.poses()))
            self._publish_stop()
            if leg.stage == 'QR_SCAN':
                reading = self._wait_fast_start(leg)
                if not 0. <= time.monotonic() - reading.stamp <= DEPARTURE_MAX_AGE_S:
                    raise self._stale_departure(reading)
            else:
                if not self._stopped():
                    raise CorridorStop("下发前未确认静止")
                reading = self._read_corridor()
                leg.validate(self.field, reading.pose)
            client.upload(leg, self.deadline-time.monotonic())
            self.settled = False
            while rclpy.ok():
                reading = self._read_corridor()
                final = reading.pose
                now = time.monotonic()
                phases[self._leg_phase] = phases.get(self._leg_phase,0.)+now-previous
                previous = now
                if not 0. <= now - reading.stamp <= .25:
                    raise CorridorStop(f"F429 执行期间 OPS 反馈过期，RK 样本年龄 {(now-reading.stamp)*1000:.0f} ms")
                status = client.poll(now)
                if status is not None and status.state in (status.RUNNING, status.DONE):
                    self._leg_phase = 'f429_'+leg.parts[status.index].kind
                    self._monitor_segments(reading,status)
                    if status.state == status.DONE:
                        self._leg_phase = 'f429_settle'
                        if not self._stopped():
                            raise CorridorStop('F429 到达后 OPS 未确认静止')
                        final = self._read_corridor().pose
                        if not self._segment_final_ok(leg, final, xy_tol, yaw_tol):
                            raise CorridorStop('F429 到达后地图位姿不一致')
                        break
                # Poll at 50 Hz including the sweep cost, without piling up missed ticks.
                time.sleep(max(0., .020-(time.monotonic()-now)))
            else:
                raise CorridorStop("ROS 已关闭")
        except (ValueError,DriveError) as exc:
            error = str(exc)
            client.cancel()
            self._leg_phase = 'fault_stop'
            self._fast_frames.append(dict(stamp=time.monotonic(),phase='fault_stop',
                                          error=error,command=(0.,0.,0.)))
            if not self._stopped():
                error += '，未收到停稳确认'
        finally:
            client.cancel()
            self._publish_stop()
            now = time.monotonic()
            phases[self._leg_phase] = phases.get(self._leg_phase,0.)+now-previous
            self.last_leg_metrics = self._build_leg_metrics(
                target=leg.goal, final_pose=final, duration_s=now-started, phase_s=phases,
                attempts=1, track_count=len(leg.parts))
            self.last_leg_metrics.update(executor='f429', braking_frames=self._fast_frames,
                max_poll_gap_ms=round(1000*getattr(client,'max_poll_gap',0.),2))
            self._fast_frames = None
            self._leg_phase = 'idle'
        return not error, error

    def _run_fast_leg(self, leg, timeout, xy_tol, yaw_tol):
        if getattr(self, 'segment_client', None):
            return self._run_segment_leg(leg,timeout,xy_tol,yaw_tol)
        started = time.monotonic()
        self.deadline = started + timeout
        self._begin_leg_metrics(leg.stage, leg.poses())
        self._reset_pose_sample()
        self.last_leg_metrics = None
        self._fast_frames = []
        self._tracking_metrics = {}
        xy_tol = min(xy_tol, FINAL_XY_TOL)
        yaw_tol = min(yaw_tol, math.radians(.5))
        phases = {}
        previous = started
        self._leg_phase = 'start'
        error = ''
        final = None
        terminal_since = None
        try:
            departure = leg.stage == 'QR_SCAN'
            if not departure:
                leg.validate(self.field, self._read_corridor().pose)
            tracker = FastTracker(leg, self.field)
            # Station dwell clears the command history, but the chassis
            # response persists. Relearn damping on each new map run.
            if departure:
                self._fast_high_response = False
            tracker.high_response = getattr(self, '_fast_high_response', False)
            self.path_pub.publish(self.path_message(leg.poses()))
            self._publish_stop()
            while not departure and (not self._smoothed_history
                                     or time.monotonic() - self._smoothed_history[-1][0] > .10):
                self._read_corridor(waiting_at_start=departure)
                if time.monotonic() - started > .4:
                    raise CorridorStop('no fresh velocity smoother output')
                self._publish_stop()
                time.sleep(.02)
            initial = self._wait_fast_start(leg) if departure else None
            # Nav2 stops publishing after a quiet dwell. Do not mix the last
            # leg's history with one new zero and immediately request motion.
            priming = not departure
            prime_start = time.monotonic()
            while True:
                reading = initial if initial is not None else self._read_corridor()
                initial = None
                final = reading.pose
                now = time.monotonic()
                if priming:
                    if not (self._motion_stopped(reading) and
                            FastTracker.rest_history_ready(self._smoothed_history, reading.stamp)):
                        self._publish_stop()
                        if now - prime_start > .65:
                            raise CorridorStop(f'{leg.stage}: no continuous stopped smoother history')
                        time.sleep(.02)
                        continue
                    leg.validate(self.field, reading.pose)
                    priming = False
                phases[self._leg_phase] = phases.get(self._leg_phase, 0.) + now - previous
                previous = now
                if tracker.elapsed >= leg.duration:
                    if terminal_since is None:
                        terminal_since = now
                    elif now - terminal_since > 3.0:
                        raise CorridorStop(f'{leg.stage}: terminal pose did not settle')
                if (tracker.elapsed >= leg.duration and self._at_pose(final, leg.goal, xy_tol, yaw_tol)
                        and math.hypot(*reading.velocity[:2]) <= LINE_SETTINGS.arrival_speed_m_s
                        and abs(reading.velocity[2]) < .06):
                    self._leg_phase = 'settle'
                    if not self._stopped():
                        raise CorridorStop('fast leg stop not confirmed')
                    reading = self._read_corridor()
                    final = reading.pose
                    if self._at_pose(final, leg.goal, xy_tol, yaw_tol) and self._motion_stopped(reading):
                        self._fast_high_response = tracker.high_response
                        break
                    # A stop confirmation samples the car over several controller ticks.
                    # Discard the pre-stop prediction and resample before any trim.
                    tracker.last = reading.stamp
                    continue
                values = tracker.command(reading, self._smoothed_history)
                self._leg_phase = 'fast_' + tracker.phase
                self._tracking_metrics = tracker.metrics
                self._guard_corridor_command(reading, values, arc=tracker.arc_guard)
                if tracker.waiting or (tracker.phase in ('line', 'reverse') and tracker.entry.released):
                    self._fast_frames[-1].update(
                        aligning=tracker.waiting, lane_error_mm=round(tracker.entry.offset * 1000, 2),
                        lane_drift_mm_s=round(tracker.entry.drift * 1000, 2))
                self._command(reading, values, False)
                time.sleep(.02)
        except (ValueError, DriveError) as exc:
            error = str(exc)
            self._publish_stop()
            now = time.monotonic()
            phases[self._leg_phase] = phases.get(self._leg_phase, 0.) + now - previous
            previous = now
            self._leg_phase = 'fault_stop'
            self._fast_frames.append(dict(stamp=now, phase='fault_stop', error=error,
                                          command=(0.0, 0.0, 0.0)))
            if not self._stopped():
                error += ' (stop feedback unavailable or did not settle)'
            if self.last_reading is not None:
                final = self.last_reading.pose
        finally:
            self._publish_stop()
            now = time.monotonic()
            phases[self._leg_phase] = phases.get(self._leg_phase, 0.) + now - previous
            self.last_leg_metrics = self._build_leg_metrics(
                target=leg.goal, final_pose=final, duration_s=now - started, phase_s=phases,
                attempts=1, track_count=len(leg.parts))
            self.last_leg_metrics['braking_frames'] = self._fast_frames
            self._fast_frames = None
            self._tracking_metrics = {}
            self._leg_phase = 'idle'
        return not error, error

    def _run_mpi_leg(
        self, leg, timeout, on_replan, *, stage="",
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        if self.unconfirmed_goal:
            return False, "previous FollowPath did not acknowledge stop; restart navigation"
        if getattr(self, 'ops_fast_route', False) and hasattr(leg, 'parts'):
            return self._run_fast_leg(leg, timeout, xy_tol, yaw_tol)
        if getattr(self, 'segment_client', None):
            return False, "F429 模式需要完整的快速路线运动段"
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        target = leg.goal
        self._begin_leg_metrics(stage, ref_poses=leg.poses())
        self.last_leg_metrics = None
        t_leg_start = time.monotonic()
        mode = self.controller_mode
        track_phase = "ops" if mode == "ops" else "mppi"
        t_dep = 0.0
        t_pivot = 0.0
        t_mppi = 0.0
        t_dock = 0.0
        attempts = 0
        try:
            for attempt in range(2):
                attempts = attempt + 1
                recovery = bool(attempt)
                self._leg_phase = "idle"
                try:
                    # Keep the footprint-checked station connector before the
                    # lane pivot. Each mode then owns the same checked tracks
                    # and returns through the station alignment sequence.
                    current = self._read().pose
                    if distance(current, leg.departure) > STAGING_XY_TOL:
                        self._leg_phase = "departure"
                        t0 = time.monotonic()
                        self._dock_sequence(
                            (leg.departure,), recovery,
                            staging_only=bool(leg.tracks) and mode != "ops",
                        )
                        t_dep += time.monotonic() - t0
                    if not leg.tracks:
                        self._leg_phase = "dock"
                        t0 = time.monotonic()
                        self._dock(
                            leg.goal, recovery, xy_tol=xy_tol, yaw_tol=yaw_tol
                        )
                        t_dock += time.monotonic() - t0
                        final = self._read().pose
                        self.last_leg_metrics = self._build_leg_metrics(
                            target=target,
                            final_pose=final,
                            duration_s=time.monotonic() - t_leg_start,
                            phase_s={
                                "departure": t_dep,
                                "pivot": 0.0,
                                track_phase: 0.0,
                                "dock": t_dock,
                            },
                            attempts=attempts,
                            track_count=0,
                        )
                        clr = (
                            f"{self._leg_min_clearance * 1000:.1f} mm"
                            if math.isfinite(self._leg_min_clearance)
                            else "n/a"
                        )
                        self.node.get_logger().info(
                            f"{mode.upper()} [{stage or 'LEG'}] done in {time.monotonic() - t_leg_start:.2f}s "
                            f"(dep={t_dep:.2f}s pivot=0.00s {track_phase}=0.00s dock={t_dock:.2f}s) "
                            f"xy={distance(final, target) * 1000:.1f} mm "
                            f"yaw={abs(math.degrees(wrap(final.yaw - target.yaw))):.2f} deg "
                            f"min_clearance={clr}"
                        )
                        return True, ""
                    last_pose = leg.departure
                    for track_index, track in enumerate(leg.tracks):
                        poses = [
                            pose for index, pose in enumerate(track.poses)
                            if index == 0 or pose != track.poses[index - 1]
                        ]
                        if not poses:
                            continue
                        current = self._read().pose
                        if mode == "ops" or abs(wrap(poses[0].yaw - current.yaw)) > math.radians(8.0):
                            self._leg_phase = "pivot"
                            t0 = time.monotonic()
                            if mode == "ops":
                                if track_index and getattr(leg, "center_axes", None) is not None:
                                    self._align_ops_heading(poses[0].yaw, recovery, corridor_pivot=True)
                                else:
                                    self._align_ops_heading(poses[0].yaw, recovery)
                            else:
                                self._align_heading(poses[0].yaw, recovery)
                            t_pivot += time.monotonic() - t0
                        self._leg_phase = track_phase
                        t0 = time.monotonic()
                        if mode == "ops":
                            if getattr(leg, "center_axes", None) is not None:
                                if track.arc_count:
                                    self._leg_phase = "ops_arc"
                                    self._follow_ops_arc(track, recovery)
                                else:
                                    self._follow_ops_line(poses, recovery, centered=True)
                            else:
                                self._follow_ops_line(poses, recovery)
                        else:
                            self._follow_path(
                                poses,
                                recovery,
                                stop_at_end=(track_index + 1 < len(leg.tracks)),
                            )
                        t_mppi += time.monotonic() - t0
                        last_pose = poses[-1]
                    terminal = []
                    if leg.alignment or last_pose != leg.approach:
                        terminal.append(leg.approach)
                    terminal.extend(leg.alignment)
                    self._leg_phase = "dock"
                    t0 = time.monotonic()
                    self._dock_sequence(
                        terminal, recovery, xy_tol=xy_tol, yaw_tol=yaw_tol
                    )
                    final_reading = self._read()
                    if not (
                        self._at_pose(final_reading.pose, target, xy_tol, yaw_tol)
                        and self._motion_stopped(final_reading)
                    ):
                        self._dock_sequence(
                            (target,), recovery, xy_tol=xy_tol, yaw_tol=yaw_tol
                        )
                    t_dock += time.monotonic() - t0
                    final = self._read().pose
                    self.last_leg_metrics = self._build_leg_metrics(
                        target=target,
                        final_pose=final,
                        duration_s=time.monotonic() - t_leg_start,
                        phase_s={
                            "departure": t_dep,
                            "pivot": t_pivot,
                            track_phase: t_mppi,
                            "dock": t_dock,
                        },
                        attempts=attempts,
                        track_count=len(leg.tracks),
                    )
                    clr = (
                        f"{self._leg_min_clearance * 1000:.1f} mm"
                        if math.isfinite(self._leg_min_clearance)
                        else "n/a"
                    )
                    self.node.get_logger().info(
                        f"{mode.upper()} [{stage or 'LEG'}] done in {time.monotonic() - t_leg_start:.2f}s "
                        f"(dep={t_dep:.2f}s pivot={t_pivot:.2f}s {track_phase}={t_mppi:.2f}s dock={t_dock:.2f}s) "
                        f"xy={distance(final, target) * 1000:.1f} mm "
                        f"yaw={abs(math.degrees(wrap(final.yaw - target.yaw))):.2f} deg "
                        f"min_clearance={clr}"
                    )
                    return True, ""
                except CorridorStop:
                    raise
                except DriveError as exc:
                    if attempt or not self._stopped() or self._reason():
                        raise
                    start = self._read().pose
                    try:
                        leg = self.plan_leg(
                            self.field,
                            start,
                            target,
                            recover=True,
                            check=True,
                            round_turns=False,
                            **({"stage": stage} if getattr(self, "ops_center_arcs", False) else {}),
                        )
                    except DriveError as plan_error:
                        raise DriveError(f"{exc}; recovery: {plan_error}") from plan_error
                    self._reset_pose_sample()
                    self._leg_ref_poses = tuple(leg.poses())
                    on_replan(leg)
        except (DriveError, ValueError) as exc:
            self._publish_stop()
            stopped = self._stopped()
            last_pose = self.last_reading.pose if self.last_reading is not None else None
            self.last_leg_metrics = self._build_leg_metrics(
                target=target,
                final_pose=last_pose,
                duration_s=time.monotonic() - t_leg_start,
                phase_s={
                    "departure": t_dep,
                    "pivot": t_pivot,
                    track_phase: t_mppi,
                    "dock": t_dock,
                },
                attempts=attempts,
                track_count=len(leg.tracks),
            )
            return False, str(exc) if stopped else f"{exc}; chassis stop not confirmed"
        finally:
            self._leg_phase = "idle"
            self._publish_stop()

    def run_connector(self, target, timeout):
        """Check an explicitly requested short departure or scan rotation."""
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        try:
            self._dock(target, False)
            return True, ""
        except DriveError as exc:
            self._stopped()
            return False, str(exc)
        finally:
            self._publish_stop()

    def run(
        self, leg, timeout, on_replan, *, stage="",
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        if not self.profile_tracking:
            return self._run_mpi_leg(
                leg, timeout, on_replan, stage=stage, xy_tol=xy_tol, yaw_tol=yaw_tol
            )
        if self.unconfirmed_goal:
            return False, "previous FollowPath did not acknowledge stop; restart navigation"
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        target = leg.goal
        self._begin_leg_metrics(stage, ref_poses=leg.poses())
        self.last_leg_metrics = None
        t_leg_start = time.monotonic()
        attempts = 0
        try:
            for attempt in range(2):
                attempts = attempt + 1
                try:
                    recovery = bool(attempt)
                    end = leg.departure
                    continuous_start = leg.tracks and leg.tracks[0].departure is not None
                    prepared_first_track = False
                    self._leg_phase = "departure"
                    if continuous_start:
                        self._dock(leg.start, recovery)
                    elif (
                        self.profile_tracking and leg.tracks
                        and distance(leg.start, leg.departure) <= 0.075
                        and self._can_dock(leg.tracks[0].poses[0])
                    ):
                        self._approach_track(leg.tracks[0].poses[0], recovery)
                        prepared_first_track = True
                    else:
                        self._dock(leg.departure, recovery)
                    for index, track in enumerate(leg.tracks):
                        first, end = track.poses[0], track.poses[-1]
                        prepared_here = index == 0 and prepared_first_track
                        prepared_first_track = False
                        continue_to_terminal = (
                            index + 1 == len(leg.tracks)
                            and (end != target or bool(leg.alignment))
                        )
                        if track.departure is None and not prepared_here:
                            self._leg_phase = "pivot"
                            current = self._read().pose
                            self._dock(Pose(current.x, current.y, first.yaw), recovery)
                        merge_next = False
                        if index + 1 < len(leg.tracks):
                            next_start = leg.tracks[index + 1].poses[0]
                            merge_next = (
                                self.profile_tracking
                                and distance(end, next_start) <= 0.005
                            )
                        if track.arc_count or distance(first, end) >= 0.10:
                            self._leg_phase = "profile"
                            self._follow_track(
                                track,
                                recovery,
                                stop_at_end=not (merge_next or continue_to_terminal),
                            )
                        if index + 1 < len(leg.tracks):
                            if merge_next:
                                self._approach_track(next_start, recovery)
                                prepared_first_track = True
                                end = next_start
                                continue
                            if distance(end, next_start) <= 0.005 and self._can_dock(
                                next_start
                            ):
                                self._dock(next_start, recovery)
                                end = next_start
                                continue
                        if not continue_to_terminal:
                            self._dock(end, recovery)
                    terminal = []
                    if (leg.alignment or end != leg.approach) and end != target:
                        terminal.append(leg.approach)
                    if end != target:
                        terminal.extend(leg.alignment)
                    self._leg_phase = "dock"
                    self._dock_sequence(terminal, recovery, xy_tol=xy_tol, yaw_tol=yaw_tol)
                    final = self._read().pose
                    if not self._at_pose(final, target, xy_tol, yaw_tol):
                        self._dock_sequence((target,), recovery, xy_tol=xy_tol, yaw_tol=yaw_tol)
                    final = self._read().pose
                    self.last_leg_metrics = self._build_leg_metrics(
                        target=target,
                        final_pose=final,
                        duration_s=time.monotonic() - t_leg_start,
                        phase_s={"departure": 0.0, "pivot": 0.0, "mppi": 0.0, "dock": 0.0},
                        attempts=attempts,
                        track_count=len(leg.tracks),
                    )
                    self.node.get_logger().info(
                        f"stopped: xy={distance(final, target) * 1000:.1f} mm "
                        f"yaw={abs(math.degrees(wrap(final.yaw - target.yaw))):.2f} deg "
                        f"longest_lateral={self.lateral.longest * 1000:.1f} mm"
                    )
                    return True, ""
                except ReplanNeeded as exc:
                    self.replans += 1
                    self.node.get_logger().warn(f"stopping to replan: {exc}")
                    if not self._stopped() or attempt or self._reason():
                        raise DriveError(str(exc)) from exc
                    start = self._read().pose
                    try:
                        leg = self.plan_leg(self.field, start, target, recover=True,
                                            spent_lateral=self.lateral.continuous, check=True,
                                            round_turns=False)
                    except DriveError as plan_error:
                        raise DriveError(f"{exc}; recovery: {plan_error}") from plan_error
                    self._reset_pose_sample()
                    self._leg_ref_poses = tuple(leg.poses())
                    on_replan(leg)
        except (DriveError, ValueError) as exc:
            self._publish_stop()
            stopped = self._stopped()
            last_pose = self.last_reading.pose if self.last_reading is not None else None
            self.last_leg_metrics = self._build_leg_metrics(
                target=target,
                final_pose=last_pose,
                duration_s=time.monotonic() - t_leg_start,
                phase_s={"departure": 0.0, "pivot": 0.0, "mppi": 0.0, "dock": 0.0},
                attempts=attempts,
                track_count=len(leg.tracks),
            )
            return False, str(exc) if stopped else f"{exc}; chassis stop not confirmed"
        finally:
            self._leg_phase = "idle"
            self._publish_stop()
