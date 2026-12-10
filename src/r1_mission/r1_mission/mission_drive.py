"""Run one competition leg using a single output to the velocity smoother."""

import ast
from dataclasses import dataclass
import math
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
    Pose, TRACK_VY,
    distance, in_body, pose_velocity, wrap,
)
from .lattice_plan import LATTICE_RESOLUTION, checked_leg
from .profile_tracker import TrackProfile
from .ops_straight import StepControl, checked_steps, connector_poses, safe_step_command
from .run_recorder import downsample_poses, signed_cross_track_error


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
        self.ops_straight = False
        self._smoothed_sample = (0.0, (0.0, 0.0, 0.0))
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
        self._smoothed_cmd = (message.linear.x, message.linear.y, message.angular.z)
        self._smoothed_sample = (time.monotonic(), self._smoothed_cmd)

    def _reason(self):
        return self.stop_reason() or (
            "navigation leg timed out" if time.monotonic() >= self.deadline else ""
        )

    def _read(self, check=True):
        if check and (reason := self._reason()):
            raise DriveError(reason)
        reading = self.read_pose()
        if reading is None:
            raise DriveError("OPS odometry unavailable or stale")
        previous = getattr(self, "last_reading", None)
        if previous is None:
            self.lateral.update(reading.pose, 0.0)
            self.last_reading = reading
        elif reading.stamp > previous.stamp:
            dt = reading.stamp - previous.stamp
            if check and (dt > 0.3 or distance(previous.pose, reading.pose) > 0.07):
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

    def _stopped(self, *, require_smoothed_zero=False):
        """Keep Nav2 output closed until fresh odometry confirms a full stop."""
        deadline = time.monotonic() + 2.0
        start = None
        requested = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            self._publish_stop()
            try:
                reading = self._read(check=False)
            except DriveError:
                start = None
                time.sleep(0.02)
                continue
            vx, vy, wz = reading.velocity
            smoothed_ok = True
            if require_smoothed_zero:
                stamp, output = self._smoothed_sample
                smoothed_ok = (stamp >= requested and time.monotonic() - stamp <= .25
                               and all(math.isfinite(v) and abs(v) <= .001 for v in output))
            if not smoothed_ok or math.hypot(vx, vy) > 0.009 or abs(wz) > 0.045:
                start = None
            elif start is None or (
                distance(start.pose, reading.pose) > 0.002
                or abs(wrap(reading.pose.yaw - start.pose.yaw)) > math.radians(0.5)
            ):
                start = reading
            elif reading.stamp - start.stamp >= 0.20:
                self.settled = True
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
        return Field(grid.data, md.size_x, md.size_y, md.resolution, origin, self.half_extents)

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
        return extents[0]

    def nominal_field(self, grid):
        if grid.header.frame_id != self.frame:
            raise DriveError("static map has an unexpected frame")
        info = grid.info
        origin = Pose(info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation))
        cells = bytes(254 if value < 0 or value >= 65 else 0 for value in grid.data)
        return Field(cells, info.width, info.height, info.resolution, origin, self._read_footprint())

    def prepare(self):
        if self.unconfirmed_goal:
            raise DriveError("previous FollowPath did not acknowledge stop; restart navigation")
        self.half_extents = self._read_footprint()
        self.last_reading = None
        self.lateral = LateralTravel()
        self.goal_yaw.reset(0.0)
        self.settled = False
        self.replans = 0
        self.slowed_for_clearance = 0
        self.last_leg_metrics = None
        self._begin_leg_metrics("")

    def snapshot(self):
        self.field = self._map()
        return self.field

    def plan_leg(
        self, field, start, goal, *, recover=False, spent_lateral=0.0, check=False,
        round_turns=True, round_start=False
    ):
        if getattr(self, 'ops_straight', False):
            if check and (reason := self._reason()):
                raise DriveError(reason)
            leg = self.network.plan(field, start, goal, recover=recover,
                                    spent_lateral=spent_lateral, allow_reverse=True)
            if leg is None:
                raise DriveError("OPS: no safe straight corridor route")
            try:
                checked_steps(field, leg.poses())
            except ValueError as exc:
                raise DriveError(str(exc)) from exc
            return leg
        if abs(field.resolution - LATTICE_RESOLUTION) > 1e-6:
            raise DriveError("Omni Lattice needs a 5 mm global costmap")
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
            try:
                leg = checked_leg(
                    field, start, departure, approach, goal, points,
                    radius=self.network.corner_radius if round_turns else 0.0,
                    lattice_departure=lattice_departure,
                    round_start=round_start and self.profile_tracking,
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

    def stop(self):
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

    def _can_dock(self, target):
        pose = self._read().pose
        _, side = in_body(target.x - pose.x, target.y - pose.y, pose.yaw)
        return abs(side) <= DOCK_LATERAL_LIMIT - 0.009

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
            values = pose_velocity(
                reading.pose, target, max_vx=max_vx, yaw_command=yaw_command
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
                if (self.settled and math.hypot(*reading.velocity[:2]) <= 0.009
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
                values = pose_velocity(
                    reading.pose, target, max_vx=max_vx, yaw_command=yaw_command
                )
                reached_final = final and (
                    values == (0.0, 0.0, 0.0)
                    or (
                        (xy_tol > FINAL_XY_TOL or yaw_tol > FINAL_YAW_TOL)
                        and self._at_pose(reading.pose, target, xy_tol, yaw_tol)
                    )
                )
                if reached_final:
                    if self._motion_stopped(reading):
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

    def _run_mpi_leg(
        self, leg, timeout, on_replan, *, stage="",
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        if self.unconfirmed_goal:
            return False, "previous FollowPath did not acknowledge stop; restart navigation"
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        target = leg.goal
        self._begin_leg_metrics(stage, ref_poses=leg.poses())
        self.last_leg_metrics = None
        t_leg_start = time.monotonic()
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
                    # The station-to-lane connector is a positioning manoeuvre,
                    # not a FollowPath segment. Move onto the lane, pivot to
                    # each rounded track's entry heading in place (so MPPI does
                    # not sweep a wide U-turn into adjacent yellow zones), and
                    # send each connected straight-arc-straight track as one
                    # FollowPath goal.
                    current = self._read().pose
                    if distance(current, leg.departure) > STAGING_XY_TOL:
                        self._leg_phase = "departure"
                        t0 = time.monotonic()
                        self._dock_sequence(
                            (leg.departure,), recovery, staging_only=bool(leg.tracks)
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
                                "mppi": 0.0,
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
                            f"MPPI [{stage or 'LEG'}] done in {time.monotonic() - t_leg_start:.2f}s "
                            f"(dep={t_dep:.2f}s pivot=0.00s mppi=0.00s dock={t_dock:.2f}s) "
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
                        if abs(wrap(poses[0].yaw - current.yaw)) > math.radians(8.0):
                            self._leg_phase = "pivot"
                            t0 = time.monotonic()
                            self._align_heading(poses[0].yaw, recovery)
                            t_pivot += time.monotonic() - t0
                        self._leg_phase = "mppi"
                        t0 = time.monotonic()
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
                            "mppi": t_mppi,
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
                        f"MPPI [{stage or 'LEG'}] done in {time.monotonic() - t_leg_start:.2f}s "
                        f"(dep={t_dep:.2f}s pivot={t_pivot:.2f}s mppi={t_mppi:.2f}s dock={t_dock:.2f}s) "
                        f"xy={distance(final, target) * 1000:.1f} mm "
                        f"yaw={abs(math.degrees(wrap(final.yaw - target.yaw))):.2f} deg "
                        f"min_clearance={clr}"
                    )
                    return True, ""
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
                    "mppi": t_mppi,
                    "dock": t_dock,
                },
                attempts=attempts,
                track_count=len(leg.tracks),
            )
            return False, str(exc) if stopped else f"{exc}; chassis stop not confirmed"
        finally:
            self._leg_phase = "idle"
            self._publish_stop()

    def _ops_stopped(self):
        self._publish_stop()
        # Wait for both OPS standstill and the smoother's actual zero output.
        if not self._stopped(require_smoothed_zero=True):
            raise DriveError("OPS: chassis or velocity smoother did not reach zero")
        return self._read().pose

    def _ops_steps(self, steps, xy_tol, yaw_tol, clocks):
        pose = self._ops_stopped()
        for i, step in enumerate(steps):
            goal = step.target
            terminal = i + 1 == len(steps)
            final_xy = terminal or (i + 2 == len(steps) and steps[-1].rotating)
            step_xy = xy_tol if final_xy else .008
            step_yaw = (yaw_tol if terminal else math.radians(.9)) if step.rotating else math.radians(1.5)
            ctrl = StepControl(step, pose, step_xy, step_yaw)
            if distance(pose, step.start) > .025:
                raise DriveError("OPS: segment start deviates from the planned waypoint")
            if not self.field.permits(pose, ctrl.path_from(pose)):
                raise DriveError("OPS: segment from the measured pose has insufficient clearance")
            if step.rotating:
                self._leg_phase = "pivot"
            elif abs(in_body(goal.x - step.start.x, goal.y - step.start.y, goal.yaw)[1]) > 0.001:
                self._leg_phase = "connector"
            else:
                self._leg_phase = "straight"
            started = time.monotonic()
            step_deadline = min(self.deadline, started + (12.0 if step.rotating else 6.0 + 12.0 * distance(step.start, goal)))
            try:
                while time.monotonic() < step_deadline:
                    reading = self._read()
                    values = safe_step_command(
                        self.field, reading.pose, reading.velocity,
                        ctrl.tick(reading.pose, reading.velocity, reading.stamp),
                    )
                    if ctrl.ready(reading.pose):
                        pose = self._ops_stopped()
                        if time.monotonic() >= step_deadline:
                            raise DriveError(f"OPS: {self._leg_phase} did not settle before timeout")
                        ctrl.tick(pose, (0., 0., 0.), time.monotonic())
                        if ctrl.ready(pose):
                            break
                    else:
                        self._command(reading, values, False)
                        time.sleep(.02)
                else:
                    raise DriveError(f"OPS: {self._leg_phase} segment timed out")
            finally:
                clocks[self._leg_phase] += time.monotonic() - started
        return pose

    def _run_ops_leg(self, leg, timeout, *, stage, xy_tol, yaw_tol):
        if self.unconfirmed_goal:
            return False, "previous FollowPath did not acknowledge stop; restart navigation"
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        target = leg.goal
        points = tuple(leg.poses())
        self._begin_leg_metrics(stage, ref_poses=points)
        self.last_leg_metrics = None
        started = time.monotonic()
        clocks = {"departure": 0., "pivot": 0., "straight": 0., "connector": 0., "mppi": 0., "dock": 0.}
        steps = ()
        final = None
        try:
            steps = checked_steps(self.field, points)
            final = self._ops_steps(steps, xy_tol, yaw_tol, clocks)
            if not self._at_pose(final, target, xy_tol, yaw_tol) and distance(final, target) <= xy_tol:
                trim = Pose(final.x, final.y, target.yaw)
                final = self._ops_steps(checked_steps(self.field, (final, trim)), xy_tol, yaw_tol, clocks)
            if not self._at_pose(final, target, xy_tol, yaw_tol):
                raise DriveError(f"OPS: stopped outside target tolerance ({distance(final, target)*1000:.1f} mm, {math.degrees(abs(wrap(final.yaw-target.yaw))):.2f} deg)")
            return True, ""
        except (DriveError, ValueError) as exc:
            self._publish_stop()
            stopped = self._stopped()
            return False, str(exc) if stopped else f"{exc}; chassis stop not confirmed"
        finally:
            latest = self.last_reading
            self.last_leg_metrics = self._build_leg_metrics(
                target=target, final_pose=latest.pose if latest is not None else final,
                duration_s=time.monotonic()-started, phase_s=clocks, attempts=1,
                track_count=sum(not step.rotating for step in steps),
            )
            self._leg_phase = "idle"
            self._publish_stop()

    def run_connector(self, target, timeout):
        """Check an explicitly requested short departure or scan rotation."""
        self.deadline = time.monotonic() + timeout
        self._reset_pose_sample()
        try:
            if getattr(self, 'ops_straight', False):
                points = connector_poses(self._read().pose, target)
                steps = checked_steps(self.field, points)
                self._begin_leg_metrics("PRE_SCAN", ref_poses=points)
                final = self._ops_steps(steps, FINAL_XY_TOL, FINAL_YAW_TOL,
                                        {"straight": 0., "pivot": 0., "connector": 0.})
                if not self._at_pose(final, target, FINAL_XY_TOL, FINAL_YAW_TOL):
                    raise DriveError("OPS: pre-scan connector missed its target")
            else:
                self._dock(target, False)
            return True, ""
        except (DriveError, ValueError) as exc:
            self._stopped()
            return False, str(exc)
        finally:
            self._publish_stop()

    def run(
        self, leg, timeout, on_replan, *, stage="",
        xy_tol=FINAL_XY_TOL, yaw_tol=FINAL_YAW_TOL
    ):
        if getattr(self, 'ops_straight', False):
            return self._run_ops_leg(leg, timeout, stage=stage, xy_tol=xy_tol, yaw_tol=yaw_tol)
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
