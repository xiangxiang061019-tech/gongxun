"""Regression checks for OPS axes, straight feedback and delayed actuation."""

import ast
from collections import deque
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from r1_mission.drive_plan import (
    DOCK_LATERAL_LIMIT, GoalYawController, LateralTravel, Pose, SWEEP_MARGIN,
    distance, in_body, pose_velocity, wrap,
)
from r1_mission.ops_arc import ARC_CLEARANCE, stopping_clearance
from r1_mission.ops_controller import (
    LINE_SETTINGS, PIVOT_PARAMETERS, OpsLineController, ops_pose_velocity, pending_translation,
    pivot_controller,
)


def line(heading, length=1.0):
    return (
        Pose(0.0, 0.0, heading),
        Pose(length * math.cos(heading), length * math.sin(heading), heading),
    )


@pytest.mark.parametrize("heading", (0.0, math.pi / 2, math.pi, -math.pi / 2))
@pytest.mark.parametrize("offset", (-0.03, 0.03))
def test_world_heading_preserves_forward_and_lateral_feedback(heading, offset):
    controller = OpsLineController(line(heading))
    pose = Pose(
        0.20 * math.cos(heading) - offset * math.sin(heading),
        0.20 * math.sin(heading) + offset * math.cos(heading),
        heading,
    )
    forward, left, angular = controller.command(pose, (0.0, 0.0, 0.0), 1.0)
    assert forward > 0.0
    assert left * offset < 0.0
    assert angular == 0.0


@pytest.mark.parametrize("error", (-0.06, 0.06))
def test_straight_keeps_heading_feedback_active(error):
    controller = OpsLineController(line(0.0))
    vx, vy, angular = controller.command(Pose(0.3, 0.0, error), (0.0, 0.0, 0.0), 1.0)
    assert angular * error < 0.0
    # Transforming the command back to the line frame preserves a straight
    # world velocity even while the robot's current heading has a small error.
    world_vx = math.cos(error) * vx - math.sin(error) * vy
    world_vy = math.sin(error) * vx + math.cos(error) * vy
    assert world_vx > 0.0
    assert world_vy == pytest.approx(0.0, abs=1e-12)


def test_endpoint_overshoot_commands_bounded_reverse_correction():
    controller = OpsLineController(line(0.0))
    command = controller.command(Pose(1.015, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0)
    assert -0.12 <= command[0] < 0.0


def test_forward_brakes_earlier_with_measured_momentum():
    quiet = OpsLineController(line(0.0))
    moving = OpsLineController(line(0.0))
    pose = Pose(0.92, 0.0, 0.0)
    assert moving.command(pose, (0.4, 0.0, 0.0), 1.0)[0] < quiet.command(
        pose, (0.0, 0.0, 0.0), 1.0
    )[0]


def test_pending_translation_integrates_only_the_recent_command_window():
    history = (
        (0.80, (0.2, -0.04, 0.0)), (0.85, (0.2, -0.04, 0.0)),
        (0.90, (0.4, 0.02, 0.0)), (0.95, (0.0, 0.02, 0.0)),
        (1.02, (0.6, 0.00, 0.0)),
    )
    assert pending_translation(history, 1.0) == pytest.approx((0.035, -0.001))


@pytest.mark.parametrize("stamps", ((0.90, 0.95), (0.80, 0.92), (0.80, 0.85)))
def test_pending_translation_rejects_incomplete_or_stale_command_history(stamps):
    history = tuple((stamp, (0.30, 0.0, 0.0)) for stamp in stamps)
    assert pending_translation(history, 1.0) is None


def test_planned_line_accounts_for_commands_still_reaching_the_motors():
    poses = line(0.0)
    history = tuple((stamp, (0.50, 0.0, 0.0)) for stamp in (0.80, 0.85, 0.90, 0.95))
    pose = Pose(0.94, 0.0, 0.0)
    measured = (0.20, 0.0, 0.0)
    assert OpsLineController(poses).command(pose, measured, 1.0)[0] > 0.0
    command = OpsLineController(poses).command(pose, measured, 1.0, command_history=history)
    assert -LINE_SETTINGS.reverse_limit_m_s <= command[0] < 0.0


def test_station_predictor_uses_body_lateral_magnitude_without_changing_direction():
    current, target = Pose(0.0, 0.0, 0.0), Pose(0.0, 0.02, 0.0)
    actual = ops_pose_velocity(current, target, (0.0, 0.0, 0.0), max_vx=0.30,
                               yaw_command=0.0, pending=(0.0, 0.01))
    assert actual[0] == actual[2] == 0.0
    assert actual[1] == pytest.approx(LINE_SETTINGS.station_predict_kp_s_inv * (0.02 - LINE_SETTINGS.station_lateral_response_gain * 0.01))


def test_isolated_velocity_spike_is_filtered_and_duplicate_stamp_does_not_advance_it():
    controller = OpsLineController(line(0.0))
    pose = Pose(0.9, 0.0, 0.0)
    controller.command(pose, (0.0, 0.0, 0.0), 1.0)
    controller.command(pose, (5.0, -5.0, 10.0), 1.02)
    assert controller._velocity == pytest.approx((0.13, -0.04, 0.68))
    filtered = controller._velocity
    controller.command(pose, (-5.0, 5.0, -10.0), 1.02)
    assert controller._velocity == filtered


@pytest.mark.parametrize("bad", (math.nan, math.inf, -math.inf))
def test_invalid_ops_values_raise_before_generating_velocity(bad):
    controller = OpsLineController(line(0.0))
    with pytest.raises(ValueError, match="non-finite"):
        controller.command(Pose(0.2, bad, 0.0), (0.0, 0.0, 0.0), 1.0)
    with pytest.raises(ValueError, match="non-finite"):
        controller.command(Pose(0.2, 0.0, 0.0), (bad, 0.0, 0.0), 1.0)


def test_curve_and_reverse_paths_cannot_enter_straight_executor():
    with pytest.raises(ValueError):
        OpsLineController((Pose(0.0, 0.0, 0.0), Pose(0.2, 0.1, 0.0)))
    with pytest.raises(ValueError):
        OpsLineController((Pose(0.0, 0.0, 0.0), Pose(-0.2, 0.0, 0.0)))
    with pytest.raises(ValueError):
        OpsLineController((Pose(0.0, 0.0, 0.0), Pose(0.2, 0.0, 0.1)))


def test_pivot_keeps_selected_direction_when_yaw_wraps_at_180_degrees():
    controller = pivot_controller()
    controller.reset(0.0)
    first = controller.command(math.radians(179.9), 0.0, 0.0)
    for index in range(1, 11):
        yaw = math.radians(-179.9 if index % 2 else 179.9)
        command = controller.command(yaw, 0.8, index * 0.02)
        assert command * first > 0.0
        assert abs(command) <= PIVOT_PARAMETERS["max_wz"]


class DelayedBase:
    """20 Hz configured smoother followed by 100 ms command latency.

    Axis gains are response magnitudes in this model. The established wire
    lateral sign is already accounted for by the body's left-positive axis.
    This is an offline regression model and gives no physical accuracy claim.
    """

    def __init__(self, pose, delay_s=0.10):
        self.pose = pose
        self.velocity = (0.0, 0.0, 0.0)
        self.smoothed = [0.0, 0.0, 0.0]
        self.delay = deque([(0.0, 0.0, 0.0)] * round(delay_s / 0.01))
        self.index = 0

    def step(self, command):
        if self.index % 5 == 0:
            for axis, (accel, decel, deadband) in enumerate(zip(
                (0.50, 0.25, 1.75), (0.65, 0.25, 2.0), (0.005, 0.005, 0.01)
            )):
                previous, target = self.smoothed[axis], command[axis]
                accelerating = target * previous >= 0.0 and abs(target) > abs(previous)
                maximum_change = (accel if accelerating else decel) * 0.05
                self.smoothed[axis] += max(-maximum_change, min(maximum_change, target - previous))
                if abs(self.smoothed[axis]) < deadband:
                    self.smoothed[axis] = 0.0
        self.delay.append((self.smoothed[0], 1.45 * self.smoothed[1], 0.78 * self.smoothed[2]))
        self.velocity = self.delay.popleft()
        x, y, yaw = self.pose
        vx, vy, angular = self.velocity
        self.pose = Pose(
            x + 0.01 * (math.cos(yaw) * vx - math.sin(yaw) * vy),
            y + 0.01 * (math.sin(yaw) * vx + math.cos(yaw) * vy),
            wrap(yaw + 0.01 * angular),
        )
        self.index += 1


@pytest.mark.parametrize("heading", (0.0, math.pi / 2, math.pi, -math.pi / 2))
@pytest.mark.parametrize("offset", (-0.03, 0.03))
def test_straight_converges_with_smoothing_delay_and_axis_gains(heading, offset):
    poses = line(heading)
    controller = OpsLineController(poses)
    base = DelayedBase(Pose(-offset * math.sin(heading), offset * math.cos(heading), heading + 0.05))
    command = (0.0, 0.0, 0.0)
    for index in range(800):
        if index % 2 == 0:
            command = controller.command(base.pose, base.velocity, index * 0.01)
        base.step(command)
    assert distance(base.pose, poses[-1]) <= 0.004
    assert abs(wrap(base.pose.yaw - heading)) <= math.radians(0.8)
    assert math.hypot(*base.velocity[:2]) <= 0.009


@pytest.mark.parametrize("target_deg", (-179.9, -90.0, 90.0, 179.9))
def test_pivot_converges_with_smoothing_delay_and_axis_gain(target_deg):
    target = math.radians(target_deg)
    controller = pivot_controller()
    controller.reset(target)
    base = DelayedBase(Pose(0.0, 0.0, 0.0))
    command = (0.0, 0.0, 0.0)
    for index in range(650):
        if index % 2 == 0:
            command = (0.0, 0.0, controller.command(base.pose.yaw, base.velocity[2], index * 0.01))
        base.step(command)
    assert distance(base.pose, Pose(0.0, 0.0, target)) == 0.0
    assert abs(wrap(base.pose.yaw - target)) <= math.radians(0.8)
    assert abs(base.velocity[2]) <= 0.045


def drive_method(name, extra_namespace=None):
    """Load a real executor method without requiring a Windows ROS install."""
    source = Path(__file__).resolve().parents[1] / "r1_mission/mission_drive.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "MissionDrive")
    method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == name)
    namespace = {
        "math": math, "Pose": Pose, "wrap": wrap, "pivot_controller": pivot_controller,
        "DriveError": RuntimeError, "ReplanNeeded": RuntimeError,
        "CorridorStop": type("CorridorStop", (RuntimeError,), {}),
        "time": SimpleNamespace(monotonic=lambda: 0.0, sleep=lambda _: None),
        "FINAL_XY_TOL": 0.004, "FINAL_YAW_TOL": math.radians(0.6),
        "STAGING_XY_TOL": 0.012, "distance": distance,
        "ops_pose_velocity": ops_pose_velocity, "pose_velocity": pose_velocity,
        "pending_translation": pending_translation,
        "LINE_SETTINGS": LINE_SETTINGS, "SWEEP_MARGIN": SWEEP_MARGIN,
        "DOCK_LATERAL_LIMIT": DOCK_LATERAL_LIMIT, "in_body": in_body,
        "STAGING_YAW_TOL": math.radians(3.0),
    }
    namespace.update(extra_namespace or {})
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), "exec"), namespace)
    return namespace[method.name]


def test_ops_pivot_checks_stop_even_if_legacy_dock_marked_settled():
    calls = []
    reading = SimpleNamespace(pose=Pose(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), stamp=1.0)
    drive = SimpleNamespace(
        settled=True, deadline=5.0,
        _read=lambda: reading,
        _stopped=lambda: calls.append("stop") or True,
        _motion_stopped=lambda _: True,
        field=SimpleNamespace(permits=lambda *_: True),
        _command=lambda *_: pytest.fail("already aligned chassis must finish its stop gate"),
    )
    drive_method("_align_ops_heading")(drive, 0.0, False)
    assert calls, "legacy settled state must not skip the OPS/smoother stop gate"


@pytest.mark.parametrize("disturbance", ("heading", "velocity"))
def test_ops_pivot_rechecks_motion_and_heading_after_stop_confirmation(disturbance):
    state = {"stops": 0, "reads": 0}

    def stop():
        state["stops"] += 1
        return True

    def read():
        state["reads"] += 1
        after_pivot_stop = state["stops"] >= 2
        yaw = 0.10 if state["reads"] == 1 else 0.0
        if after_pivot_stop and disturbance == "heading":
            yaw = 0.03
        rate = 0.10 if after_pivot_stop and disturbance == "velocity" else 0.0
        return SimpleNamespace(pose=Pose(0.0, 0.0, yaw), velocity=(0.0, 0.0, rate), stamp=1.0)

    class CorrectionRequired(Exception):
        pass

    def command(*_):
        raise CorrectionRequired()

    drive = SimpleNamespace(
        settled=True, deadline=5.0, _read=read, _stopped=stop,
        _motion_stopped=lambda reading: abs(reading.velocity[2]) <= 0.045,
        field=SimpleNamespace(permits=lambda *_: True), _command=command,
    )
    with pytest.raises(CorrectionRequired):
        drive_method("_align_ops_heading")(drive, 0.0, False)


def test_ops_pivot_rejects_unconfirmed_stop_before_any_motion():
    drive = SimpleNamespace(settled=True, _stopped=lambda: False)
    with pytest.raises(RuntimeError, match="confirm stop before"):
        drive_method("_align_ops_heading")(drive, 0.0, False)


def test_ops_pivot_rejects_actual_position_without_rotational_clearance():
    reading = SimpleNamespace(pose=Pose(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), stamp=1.0)
    drive = SimpleNamespace(
        settled=True, _read=lambda: reading, _stopped=lambda: True,
        field=SimpleNamespace(permits=lambda *_: False),
    )
    with pytest.raises(RuntimeError, match="chassis clearance"):
        drive_method("_align_ops_heading")(drive, math.pi / 2, False)


@pytest.mark.parametrize("reason", (
    "operator cancelled", "OPS odometry unavailable or stale", "navigation leg timed out",
))
def test_executor_stops_on_cancel_stale_ops_and_timeout(reason):
    calls = []

    def read():
        raise RuntimeError(reason)

    target = Pose(1.0, 0.0, 0.0)
    leg = SimpleNamespace(goal=target, tracks=(), poses=lambda: (Pose(0.0, 0.0, 0.0), target))
    drive = SimpleNamespace(
        controller_mode="ops", unconfirmed_goal=False, last_reading=None,
        _reset_pose_sample=lambda: None, _begin_leg_metrics=lambda *_args, **_kwargs: None,
        _read=read, _reason=lambda: reason,
        _publish_stop=lambda: calls.append("zero"),
        _stopped=lambda: calls.append("stop_confirm") or True,
        _build_leg_metrics=lambda **kwargs: kwargs,
    )
    ok, message = drive_method("_run_mpi_leg")(drive, leg, 10.0, lambda _: pytest.fail("cancel must not replan"))
    assert not ok
    assert message == reason
    assert calls.count("zero") >= 2
    assert "stop_confirm" in calls
    assert drive._leg_phase == "idle"


def test_corridor_lost_localization_stops_without_automatic_replan():
    class Stop(RuntimeError):
        pass

    def lost_pose():
        raise RuntimeError("OPS odometry unavailable or stale")

    stops = []
    read = drive_method("_read_corridor", {"CorridorStop": Stop})
    drive = SimpleNamespace(_read=lost_pose, _leg_stage="STORAGE_1",
                            _publish_stop=lambda: stops.append(True))
    with pytest.raises(Stop, match="STORAGE_1: OPS odometry unavailable"):
        read(drive)
    assert stops == [True]


def test_corridor_guard_rejects_stale_smoother_and_low_predicted_clearance():
    guard = drive_method("_guard_corridor_command", {
        "ARC_CLEARANCE": ARC_CLEARANCE, "stopping_clearance": stopping_clearance,
    })
    reading = SimpleNamespace(pose=Pose(0, 0, 0), velocity=(0, 0, 0), stamp=0.0)
    stops = []
    drive = SimpleNamespace(_leg_stage="STORAGE_1", _smoothed_history=(),
                            field=SimpleNamespace(clearance=lambda _: .019,
                                                  sweep_clearance=lambda *_: .019),
                            _publish_stop=lambda: stops.append(True))
    with pytest.raises(RuntimeError, match="smoother feedback is stale"):
        guard(drive, reading, (0, 0, 0), arc=True)
    drive._smoothed_history = ((0.0, (0, 0, 0)),)
    with pytest.raises(RuntimeError, match="braking clearance 19.0 mm"):
        guard(drive, reading, (0, 0, 0), arc=True)
    assert stops == [True]


@pytest.mark.parametrize("mode", ("ops", "mppi"))
def test_normal_leg_routes_to_selected_controller(mode):
    calls = []
    start, end = line(0.0)
    readings = iter((start, start, end, end))
    logger = SimpleNamespace(info=lambda _: None)
    leg = SimpleNamespace(
        goal=end, departure=start, approach=end, alignment=(),
        tracks=(SimpleNamespace(poses=(start, end)),), poses=lambda: (start, end),
    )
    drive = SimpleNamespace(
        controller_mode=mode, unconfirmed_goal=False, last_reading=None,
        _reset_pose_sample=lambda: None, _begin_leg_metrics=lambda *_args, **_kwargs: None,
        _read=lambda: SimpleNamespace(pose=next(readings), velocity=(0.0, 0.0, 0.0)),
        _align_ops_heading=lambda *_: calls.append("pivot"),
        _align_heading=lambda *_: calls.append("mppi_pivot"),
        _follow_ops_line=lambda *_: calls.append("ops"),
        _follow_path=lambda *_args, **_kwargs: calls.append("mppi"),
        _dock_sequence=lambda *_args, **_kwargs: None,
        _at_pose=lambda *_: True, _motion_stopped=lambda _: True,
        _publish_stop=lambda: calls.append("zero"),
        _build_leg_metrics=lambda **kwargs: kwargs,
        _leg_min_clearance=math.inf, node=SimpleNamespace(get_logger=lambda: logger),
    )
    ok, message = drive_method("_run_mpi_leg")(drive, leg, 10.0, lambda _: None)
    assert ok, message
    assert mode in calls
    assert ("mppi" if mode == "ops" else "ops") not in calls
    if mode == "ops":
        assert calls.index("pivot") < calls.index("ops")
        assert drive.last_leg_metrics["phase_s"]["ops"] == 0.0


@pytest.mark.parametrize("mode,radius", (("ops", 0.0), ("mppi", 0.24)))
def test_planning_uses_the_same_geometry_mode_as_execution(mode, radius):
    start, end = line(0.0)
    captured = {}
    expected = SimpleNamespace(tracks=())

    def checked(*_args, **kwargs):
        captured.update(kwargs)
        return expected

    def stamped(pose):
        return SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=pose.x, y=pose.y), orientation=pose.yaw,
        ))

    result = SimpleNamespace(status=4, result=SimpleNamespace(path=SimpleNamespace(
        header=SimpleNamespace(frame_id="map"), poses=[stamped(start), stamped(end)],
    )))
    future = SimpleNamespace(result=lambda: result)
    handle = SimpleNamespace(get_result_async=lambda: future)
    drive = SimpleNamespace(
        controller_mode=mode, profile_tracking=False, frame="map",
        planner=SimpleNamespace(wait_for_server=lambda **_: True),
        network=SimpleNamespace(corner_radius=0.24, access_points=lambda *_args, **_kwargs: ((start, end),)),
        _pose_msg=lambda value: value, _goal_handle=lambda *_args, **_kwargs: handle,
        _wait=lambda *_args, **_kwargs: True,
        node=SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda _: None)),
    )
    method = drive_method("plan_leg", {
        "LATTICE_RESOLUTION": 0.005, "checked_leg": checked, "yaw": lambda value: value,
        "ComputePathToPose": SimpleNamespace(Goal=lambda **kwargs: SimpleNamespace(**kwargs)),
        "GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4),
    })
    assert method(drive, SimpleNamespace(resolution=0.005), start, end, round_start=True) is expected
    assert captured["radius"] == radius
    assert captured["round_start"] is False


@pytest.mark.parametrize("heading", (0.0, math.pi / 2, math.pi, -math.pi / 2))
def test_station_brakes_forward_and_sideways_in_both_directions(heading):
    current = Pose(0.0, 0.0, heading)
    for sign in (-1.0, 1.0):
        for axis in (0, 1):
            forward, side = (sign * 0.025, 0.0) if axis == 0 else (0.0, sign * 0.025)
            target = Pose(
                math.cos(heading) * forward - math.sin(heading) * side,
                math.sin(heading) * forward + math.cos(heading) * side,
                heading,
            )
            velocity = [0.0, 0.0, 0.0]
            velocity[axis] = sign * 0.06
            quiet = ops_pose_velocity(current, target, (0.0, 0.0, 0.0), max_vx=0.30, yaw_command=0.0)
            moving = ops_pose_velocity(current, target, velocity, max_vx=0.30, yaw_command=0.0)
            assert quiet[axis] * sign > 0.0
            assert 0.0 < moving[axis] * sign < quiet[axis] * sign


def test_station_deadband_stays_zero_with_residual_velocity_and_preserves_yaw_command():
    command = ops_pose_velocity(
        Pose(0.0, 0.0, math.pi / 2), Pose(0.001, -0.001, math.pi / 2),
        (0.1, -0.1, 0.2), max_vx=0.30, yaw_command=-0.08,
    )
    assert command == (0.0, 0.0, -0.08)


def test_station_rejects_nonfinite_pose_velocity_and_settings():
    current, target = line(0.0)
    for bad in (math.nan, math.inf, -math.inf):
        for pose, velocity, maximum, angular in (
            (Pose(bad, 0.0, 0.0), (0.0, 0.0, 0.0), 0.30, 0.0),
            (current, (0.0, bad, 0.0), 0.30, 0.0),
            (current, (0.0, 0.0, 0.0), bad, 0.0),
            (current, (0.0, 0.0, 0.0), 0.30, bad),
        ):
            with pytest.raises(ValueError, match="non-finite"):
                ops_pose_velocity(pose, target, velocity, max_vx=maximum, yaw_command=angular)


@pytest.mark.parametrize("delay_s,offset", ((0.10, 0.065), (0.10, -0.065), (0.15, 0.065), (0.15, -0.065)))
def test_station_lateral_stop_converges_with_raw_velocity_spike_and_delay(delay_s, offset):
    base = DelayedBase(Pose(0.0, 0.0, 0.0), delay_s=delay_s)
    target = Pose(0.0, offset, 0.0)
    command = (0.0, 0.0, 0.0)
    maximum_overshoot = 0.0
    drive = SimpleNamespace(controller_mode="ops")
    pose_command = drive_method("_pose_command")
    stopped_since = None
    confirmed_stop_at = None
    for index in range(1000):
        if index % 2 == 0:
            measured = list(base.velocity)
            if index == 60:
                measured[1] = 5.0
            reading = SimpleNamespace(pose=base.pose, velocity=measured, stamp=index * 0.01)
            command = pose_command(drive, reading, target, max_vx=0.30, yaw_command=0.0)
        base.step(command)
        maximum_overshoot = max(maximum_overshoot, math.copysign(1.0, offset) * (base.pose.y - offset))
        stopped = (
            distance(base.pose, target) <= 0.003
            and math.hypot(*base.velocity[:2]) <= 0.009
            and math.hypot(*base.smoothed[:2]) <= 0.009
        )
        if stopped:
            if stopped_since is None:
                stopped_since = index * 0.01
            if index * 0.01 - stopped_since >= 0.20 and confirmed_stop_at is None:
                confirmed_stop_at = index * 0.01
        else:
            assert confirmed_stop_at is None, "station control restarted after a confirmed 0.2 s stop"
            stopped_since = None
    assert distance(base.pose, target) <= 0.003
    assert math.hypot(*base.velocity[:2]) <= 0.009
    assert confirmed_stop_at is not None and confirmed_stop_at <= 3.0
    assert maximum_overshoot <= 0.012


@pytest.mark.parametrize("mode", ("ops", "mppi", "profile"))
def test_station_pose_command_routes_only_ops_to_momentum_feedback(mode):
    current, target = line(0.0, length=0.05)
    reading = SimpleNamespace(pose=current, velocity=(0.1, 0.05, 0.0), stamp=1.0)
    actual = drive_method("_pose_command")(
        SimpleNamespace(controller_mode=mode), reading, target, max_vx=0.30, yaw_command=0.12,
    )
    if mode == "ops":
        expected = ops_pose_velocity(current, target, reading.velocity, max_vx=0.30, yaw_command=0.12)
    else:
        expected = pose_velocity(current, target, max_vx=0.30, yaw_command=0.12)
    assert actual == expected


def test_station_velocity_filter_clamps_first_sample_and_filters_fresh_spikes_only():
    drive = SimpleNamespace(controller_mode="ops")
    method = drive_method("_pose_command")
    current, target = line(0.0)

    def command(velocity, stamp):
        return method(drive, SimpleNamespace(pose=current, velocity=velocity, stamp=stamp), target,
                      max_vx=0.30, yaw_command=0.0)

    command((5.0, -5.0, 10.0), 1.0)
    assert drive._station_velocity == (0.65, -0.20, 3.4)
    command((0.0, 0.0, 0.0), 1.02)
    assert drive._station_velocity == pytest.approx((0.52, -0.16, 2.72))
    expected = drive._station_velocity
    command((-5.0, 5.0, -10.0), 1.02)
    command((-5.0, 5.0, -10.0), 1.01)
    assert drive._station_velocity == expected
    assert drive._station_velocity_stamp == 1.02


def test_reset_pose_samples_clears_station_filter_before_the_next_connector():
    drive = SimpleNamespace(
        last_reading=object(), lateral=LateralTravel(),
        _station_velocity=(0.2, 0.1, 0.0), _station_velocity_stamp=1.0,
    )
    drive_method("_reset_pose_sample")(drive)
    assert drive.last_reading is None and drive.lateral.previous is None
    assert drive._station_velocity is None and drive._station_velocity_stamp is None


def test_station_filter_rejects_nonfinite_velocity_and_stamp_before_state_mutation():
    drive = SimpleNamespace(controller_mode="ops")
    method = drive_method("_pose_command")
    current, target = line(0.0)
    for bad in (math.nan, math.inf, -math.inf):
        for velocity, stamp in (((0.0, bad, 0.0), 1.0), ((0.0, 0.0, 0.0), bad)):
            with pytest.raises(ValueError, match="non-finite"):
                method(drive, SimpleNamespace(pose=current, velocity=velocity, stamp=stamp), target,
                       max_vx=0.30, yaw_command=0.0)
    assert not hasattr(drive, "_station_velocity_stamp")


@pytest.mark.parametrize("mode,check,reject", (("ops", True, True), ("ops", False, False), ("mppi", True, False)))
def test_actual_clearance_guard_records_the_sample_before_rejecting_ops_only(mode, check, reject):
    samples = []
    reading = SimpleNamespace(pose=Pose(1.0, 1.0, 0.0), velocity=(0.0, 0.0, 0.0), stamp=1.0)
    drive = SimpleNamespace(
        controller_mode=mode, _reason=lambda: "", read_pose=lambda: reading,
        lateral=LateralTravel(), field=SimpleNamespace(clearance=lambda _: 0.002),
        _sample_callback=lambda **kwargs: samples.append(kwargs),
    )
    method = drive_method("_read")
    if reject:
        with pytest.raises(RuntimeError, match="clearance"):
            method(drive, check=check)
    else:
        assert method(drive, check=check) is reading
    assert samples[0]["clearance_m"] == 0.002
    assert drive._leg_min_clearance == 0.002


@pytest.mark.parametrize("method_name", ("_dock", "_dock_sequence"))
def test_ops_station_at_target_still_requires_full_stop_confirmation(method_name):
    target = Pose(1.2, 0.3, math.pi / 2)
    reading = SimpleNamespace(pose=target, velocity=(0.0, 0.0, 0.0), stamp=1.0)
    calls = []
    drive = SimpleNamespace(
        controller_mode="ops", settled=True, deadline=5.0, goal_yaw=GoalYawController(),
        _read=lambda: reading, _at_pose=lambda *_: True, _motion_stopped=lambda _: True,
        _pose_command=lambda *_args, **_kwargs: (0.0, 0.0, 0.0),
        _stopped=lambda: calls.append("stop_confirm") or True,
        _command=lambda *_: pytest.fail("station is already at its target"),
    )
    argument = (target,) if method_name == "_dock_sequence" else target
    drive_method(method_name)(drive, argument, False)
    assert calls == ["stop_confirm"]
