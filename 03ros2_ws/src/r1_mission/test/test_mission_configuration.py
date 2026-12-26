"""Exercise node wiring without importing ROS on the offline test host."""

import ast
import math
from threading import Lock
from contextlib import contextmanager
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest

from r1_mission.drive_plan import Pose, distance
from r1_mission.ops_calibration import OpsDriftCorrector, start_yaw_bias_deg
from r1_mission.ops_controller import settings_snapshot
from r1_mission.run_recorder import BASE_CONTROL_PARAMETERS, SMOOTHER_CONTROL_PARAMETERS


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "r1_mission" / "mission_node.py"
TREE = ast.parse(SOURCE.read_text(encoding="utf-8"))
NODE = next(node for node in TREE.body if isinstance(node, ast.ClassDef) and node.name == "MissionNode")


def node_method(name, **globals_):
    """Compile the actual method body with supplied dependency replacements."""
    method = next(node for node in NODE.body if isinstance(node, ast.FunctionDef) and node.name == name)
    namespace = dict(globals_)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace[name]


def test_controller_parameter_defaults_validation_and_assignment():
    initializer = next(node for node in NODE.body if isinstance(node, ast.FunctionDef) and node.name == "__init__")
    declaration = next(node for node in ast.walk(initializer)
                       if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                       and node.func.attr == "declare_parameter"
                       and node.args and isinstance(node.args[0], ast.Constant)
                       and node.args[0].value == "corridor_controller")
    assert declaration.args[1].value == "mppi"
    assert any(keyword.arg == "read_only" and keyword.value.value is True
               for keyword in declaration.args[2].keywords)
    validation = next(node for node in initializer.body
                      if isinstance(node, ast.If) and "corridor_controller" in ast.unparse(node.test))
    compiled = compile(ast.Module(body=[validation], type_ignores=[]), str(SOURCE), "exec")
    for mode in ("ops", "mppi"):
        exec(compiled, {"corridor_controller": mode})
    for mode in ("MPPI", "", "profile", 1):
        with pytest.raises(ValueError, match="corridor_controller"):
            exec(compiled, {"corridor_controller": mode})
    assert "self.drive.corridor_controller = corridor_controller" in ast.unparse(initializer)
    assert "controller_mode=self.drive.controller_mode" in ast.unparse(NODE)


def test_full_and_mission_launch_forward_controller_selection():
    full = PACKAGE.parent / "r1_bringup" / "launch" / "r1_full.launch.py"
    mission = PACKAGE / "launch" / "mission.launch.py"
    for path in (full, mission):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        declaration = next(node for node in ast.walk(tree)
                           if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                           and node.func.id == "DeclareLaunchArgument"
                           and node.args[0].value == "corridor_controller")
        arguments = {keyword.arg: ast.literal_eval(keyword.value)
                     for keyword in declaration.keywords}
        assert arguments["default_value"] == "mppi"
        assert arguments["choices"] == ["ops", "mppi"]
        assert any(isinstance(node, ast.Dict) and any(
            isinstance(key, ast.Constant) and key.value == "corridor_controller"
            for key in node.keys) for node in ast.walk(tree))
        assert any(isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                   and node.func.id == "DeclareLaunchArgument"
                   and node.args[0].value == "profile_tracking"
                   for node in ast.walk(tree))
        assert any(isinstance(node, ast.Dict) and any(
            isinstance(key, ast.Constant) and key.value == "profile_tracking"
            for key in node.keys) for node in ast.walk(tree))


@pytest.mark.parametrize("controller,profile,maximum", (
    ("ops", "false", 2.70), ("ops", "true", 1.57), ("mppi", "false", 1.57),
))
def test_full_launch_raises_base_yaw_limit_only_for_ops(controller, profile, maximum):
    source = PACKAGE.parent / "r1_bringup/launch/r1_full.launch.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    overrides = next(node for node in ast.walk(tree) if isinstance(node, ast.Dict)
                     and any(isinstance(key, ast.Constant) and key.value == "max_wz_rad_s"
                             for key in node.keys))
    value = next(value for key, value in zip(overrides.keys, overrides.values)
                 if isinstance(key, ast.Constant) and key.value == "max_wz_rad_s")
    namespace = {
        "corridor_controller": controller, "profile_tracking": profile,
        "LaunchConfiguration": lambda name: {"fast_executor":"rk","ops_fast_route":"false"}[name],
        "PythonExpression": lambda parts: eval("".join(parts)),
        "ParameterValue": lambda value, value_type: value_type(value),
    }
    assert eval(compile(ast.Expression(value), str(source), "eval"), namespace) == maximum
    namespace["LaunchConfiguration"]=lambda name: {"fast_executor":"f429","ops_fast_route":"true"}[name]
    if controller=="ops" and profile=="false":
        for key, expr in zip(overrides.keys, overrides.values):
            if isinstance(key,ast.Constant) and key.value in ("max_wz_rad_s","max_vx_m_s"):
                assert eval(compile(ast.Expression(expr), str(source), "eval"), namespace) == (
                    3.20 if key.value=="max_wz_rad_s" else 1.00)
    assert not any(isinstance(key, ast.Constant) and key.value in ("command_y_sign", "command_yaw_sign")
                   for key in overrides.keys)
    navigation = next(node for node in ast.walk(tree)
                      if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                      and node.func.id == "IncludeLaunchDescription"
                      and "navigation.launch.py" in ast.unparse(node))
    forwarded = next(keyword.value.func.value for keyword in navigation.keywords
                     if keyword.arg == "launch_arguments")
    assert {key.value for key in forwarded.keys} >= {"corridor_controller", "profile_tracking"}


def test_run_clock_starts_before_snapshot_query():
    execute = next(node for node in NODE.body
                   if isinstance(node, ast.FunctionDef) and node.name == "_execute_mission")
    calls = [node for node in ast.walk(execute) if isinstance(node, ast.Call)]
    start = next(node for node in calls
                 if isinstance(node.func, ast.Attribute) and node.func.attr == "start_run")
    capture = next(node for node in calls
                   if isinstance(node.func, ast.Attribute) and node.func.attr == "_build_config_snapshot")
    assert start.lineno < capture.lineno
    assert not any(keyword.arg == "config_snapshot" for keyword in start.keywords)


@pytest.mark.parametrize("zone,offset", [(1, -.5), (2, .5), (2, .4)])
def test_start_yaw_calibration_preserves_origin_and_relative_motion(zone, offset):
    start = SimpleNamespace(x=2.25 if zone == 1 else .15, y=.15, yaw_deg=90.)
    corr = OpsDriftCorrector()
    corr.reset_to_start_zone(start, 90.)
    now = [1.]
    clock = SimpleNamespace(monotonic=lambda: now[0])
    snapshots = []
    node = SimpleNamespace(
        stage="STARTING", ops_local_origin=True, ops_reset_ros_yaw_deg=90.,
        odom_frame="odom", base_frame="base_link", _ops_lock=Lock(), _start_samples=(),
        _execution_pose_blocker=lambda: "", _ops_corrector=corr,
        drive=SimpleNamespace(ops_fast_route=True, _motion_stopped=lambda r: abs(r.velocity[0]) < .009),
        selected_zone=zone, mission=SimpleNamespace(start_zones={zone:start}),
        recorder=SimpleNamespace(set_config_snapshot=snapshots.append),
        _publish_map_to_odom=lambda: None, _publish_ops_calibration_status=lambda: None,
        get_logger=lambda: SimpleNamespace(info=lambda msg: None))
    receive = node_method("_on_odom", Odometry=object, Pose=Pose, math=math, time=clock,
                          yaw=lambda angle: angle,
                          Reading=lambda p,v,t: SimpleNamespace(pose=p,velocity=v,stamp=t))
    align = node_method("_align_start_heading", time=clock, start_yaw_bias_deg=start_yaw_bias_deg)
    pose = SimpleNamespace(position=SimpleNamespace(x=-.0001, y=.0001), orientation=0.)
    speed = SimpleNamespace(linear=SimpleNamespace(x=0., y=0.), angular=SimpleNamespace(z=0.))
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="odom"), child_frame_id="base_link",
                          pose=SimpleNamespace(pose=pose), twist=SimpleNamespace(twist=speed))
    for i in range(18):
        now[0] += .02
        pose.orientation = math.radians(90. + offset + (.1 if i % 4 == 0 else 0.))
        receive(node,msg)
    align(node,{})
    assert snapshots[-1]["start_heading"]["bias_deg"] == pytest.approx(offset)
    mapped = corr.odom_to_map(node._odometry.pose)
    assert mapped.yaw == pytest.approx(math.pi / 2)
    assert distance(mapped, Pose(start.x, start.y, 0.)) == pytest.approx(math.sqrt(2)*.0001)
    angle = math.radians(90. + offset)
    ahead = corr.odom_to_map(Pose(math.cos(angle), math.sin(angle), angle))
    assert ahead == pytest.approx((start.x, start.y + 1., math.pi / 2))
    speed.linear.x = .02
    receive(node,msg)
    assert not node._start_samples
    node.stage = "NAVIGATING:QR_SCAN"
    speed.linear.x = 0.
    receive(node,msg)
    assert not node._start_samples


def test_republished_odometry_does_not_advance_stop_confirmation():
    now = [10.]
    receive = node_method("_on_odom", Odometry=object, Pose=Pose, math=math,
                          time=SimpleNamespace(monotonic=lambda: now[0]), yaw=lambda angle: angle,
                          Reading=lambda p,v,t: SimpleNamespace(pose=p,velocity=v,stamp=t))
    node = SimpleNamespace(stage="NAVIGATING", _last_odom_stamp=None, _station_samples=(),
                           odom_frame="odom", base_frame="base_link")
    stamp = SimpleNamespace(sec=8, nanosec=100)
    velocity = SimpleNamespace(linear=SimpleNamespace(x=0., y=0.), angular=SimpleNamespace(z=0.))
    pose = SimpleNamespace(position=SimpleNamespace(x=.35,y=1.2),orientation=0.)
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="odom",stamp=stamp),
                          child_frame_id="base_link",pose=SimpleNamespace(pose=pose),
                          twist=SimpleNamespace(twist=velocity))
    receive(node,msg)
    now[0] += .21
    receive(node,msg)
    assert node._odometry.stamp == 10. and len(node._station_samples) == 1
    stamp.nanosec += 1
    receive(node,msg)
    assert node._odometry.stamp == now[0] and len(node._station_samples) == 2


def test_no_start_yaw_adjustment_for_stale_unstable_or_displaced_origin():
    samples = [SimpleNamespace(pose=Pose(0., 0., math.radians(90.4)), stamp=i*.02)
               for i in range(16)]
    assert start_yaw_bias_deg(samples, 90., .5) is None
    assert start_yaw_bias_deg(samples[:5], 90., .1) is None
    assert start_yaw_bias_deg(samples[:5] + samples[10:], 90., .3) is None
    samples[9].pose = Pose(0., 0., math.radians(91.))
    assert start_yaw_bias_deg(samples, 90., .3) is None
    samples[9].pose = Pose(.005, 0., math.radians(90.4))
    assert start_yaw_bias_deg(samples, 90., .3) is None
    for sample in samples:
        sample.pose = Pose(0., 0., math.radians(92.))
    assert start_yaw_bias_deg(samples, 90., .3) is None


def test_navigation_setup_timer_records_success_and_failure():
    now = [10.0]
    durations = []
    node = SimpleNamespace(recorder=SimpleNamespace(
        record_navigation_setup_duration=durations.append))
    timer = node_method("_navigation_setup_timer", contextmanager=contextmanager,
                        time=SimpleNamespace(monotonic=lambda: now[0]))
    with timer(node):
        now[0] += 2.0
    with pytest.raises(RuntimeError):
        with timer(node):
            now[0] += 3.0
            raise RuntimeError("planning failed")
    assert durations == [2.0, 3.0]


def test_navigation_setup_scope_excludes_workcell_wait_and_leg_drive():
    covered = []
    for method in NODE.body:
        if not isinstance(method, ast.FunctionDef):
            continue
        for statement in ast.walk(method):
            if not isinstance(statement, ast.With):
                continue
            if not any("_navigation_setup_timer" in ast.unparse(item.context_expr)
                       for item in statement.items):
                continue
            covered.append(ast.unparse(statement))
    text = "\n".join(covered)
    for name in ("self.drive.prepare()", "self.drive.snapshot()", "self._plan_route(",
                 "self.drive.plan_leg(", "self._run_pre_scan_maneuver("):
        assert name in text
    for name in ("self._run_station_checkpoint(", "self._wait_task_code(",
                 "self.drive.run(", "checkpoint.dwell_s"):
        assert name not in text


def test_remaining_ui_route_keeps_full_report_length():
    recorded = []
    published = []
    node = SimpleNamespace(
        drive=SimpleNamespace(path_message=lambda points: points), selected_zone=1,
        recorder=SimpleNamespace(set_planned_route_length=recorded.append),
        route_pub=SimpleNamespace(publish=published.append), _publish_status=lambda: None,
    )
    legs = [SimpleNamespace(poses=lambda: (Pose(0.0, 0.0, 0.0), Pose(1.0, 0.0, 0.0))),
            SimpleNamespace(poses=lambda: (Pose(1.0, 0.0, 0.0), Pose(1.0, 2.0, 0.0)))]
    store = node_method("_store_route", distance=distance, pairwise=pairwise)
    store(node, legs)
    store(node, legs, from_index=1)
    assert recorded == [3.0, 3.0]
    assert node._route_length_m == 2.0
    assert published[-1] == list(legs[1].poses())


@pytest.mark.parametrize("available", [True, False])
def test_runtime_base_snapshot_identifies_effective_or_file_values(available):
    values = {name: index for index, name in enumerate(BASE_CONTROL_PARAMETERS)}
    request = SimpleNamespace(names=[])
    future = SimpleNamespace(done=lambda: True,
                             result=lambda: SimpleNamespace(values=list(values.values())))
    client = SimpleNamespace(wait_for_service=lambda **_: available,
                             call_async=lambda request: future)
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value={"mission_file": "mission.yaml",
                                                          "corridor_controller": "ops"}[name]),
        get_parameters_by_prefix=lambda prefix: {"corridor_controller": SimpleNamespace(value="ops")},
        drive=SimpleNamespace(controller_mode="ops"), base_parameters_client=client,
        smoother_parameters_client=SimpleNamespace(wait_for_service=lambda **_: False),
        _wait_future=lambda *args: True,
    )
    query = node_method(
        "_query_runtime_parameters", GetParameters=SimpleNamespace(Request=lambda: request),
        parameter_value_to_python=lambda value: value,
    )
    node._query_runtime_parameters = lambda *args: query(node, *args)
    build = node_method(
        "_build_config_snapshot", os=__import__("os"),
        get_package_share_directory=lambda _: "config",
        load_config_snapshot=lambda **_: {"r1_base": {"command_yaw_sign": 0.78}},
        GetParameters=SimpleNamespace(Request=lambda: request),
        BASE_CONTROL_PARAMETERS=BASE_CONTROL_PARAMETERS,
        SMOOTHER_CONTROL_PARAMETERS=SMOOTHER_CONTROL_PARAMETERS,
        parameter_value_to_python=lambda value: value,
        settings_snapshot=settings_snapshot,
    )
    snapshot = build(node)
    assert snapshot["mission_node"] == {"corridor_controller": "ops"}
    assert snapshot["controller_mode"] == "ops"
    if available:
        assert request.names == list(BASE_CONTROL_PARAMETERS)
        assert snapshot["r1_base_source"] == "runtime"
        assert snapshot["r1_base"] == values
    else:
        assert snapshot["r1_base_source"] == "config_file"
        assert snapshot["r1_base"]["command_yaw_sign"] == 0.78
        assert "unavailable" in snapshot["r1_base_query_error"]


@pytest.mark.parametrize("available", (True, False))
def test_runtime_smoother_snapshot_identifies_launch_overrides_and_fallback(available):
    runtime = dict(zip(SMOOTHER_CONTROL_PARAMETERS, (
        [0.60, 0.10, 2.70], [-0.60, -0.10, -2.70],
        [1.20, 0.50, 4.00], [-1.50, -0.50, -4.50],
        20.0, [0.005, 0.005, 0.01], "OPEN_LOOP", 0.25,
    )))
    fallback = {"max_velocity": [0.52, 0.10, 1.15]}
    requested = []
    future = SimpleNamespace(done=lambda: True,
                             result=lambda: SimpleNamespace(values=list(runtime.values())))

    def call(request):
        requested.extend(request.names)
        return future

    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value="mission.yaml"),
        get_parameters_by_prefix=lambda prefix: {},
        drive=SimpleNamespace(controller_mode="ops"),
        base_parameters_client=SimpleNamespace(wait_for_service=lambda **_: False),
        smoother_parameters_client=SimpleNamespace(wait_for_service=lambda **_: available, call_async=call),
        _wait_future=lambda *args: True,
    )
    query = node_method(
        "_query_runtime_parameters", GetParameters=SimpleNamespace(Request=lambda: SimpleNamespace(names=[])),
        parameter_value_to_python=lambda value: value,
    )
    node._query_runtime_parameters = lambda *args: query(node, *args)
    build = node_method(
        "_build_config_snapshot", os=__import__("os"),
        get_package_share_directory=lambda _: "config",
        load_config_snapshot=lambda **_: {"nav2": {"velocity_smoother": dict(fallback)}},
        BASE_CONTROL_PARAMETERS=BASE_CONTROL_PARAMETERS, SMOOTHER_CONTROL_PARAMETERS=SMOOTHER_CONTROL_PARAMETERS,
        settings_snapshot=settings_snapshot,
    )
    snapshot = build(node)
    if available:
        assert requested == list(SMOOTHER_CONTROL_PARAMETERS)
        assert snapshot["nav2"]["velocity_smoother"] == runtime
        assert snapshot["velocity_smoother_source"] == "runtime"
    else:
        assert snapshot["nav2"]["velocity_smoother"] == fallback
        assert snapshot["velocity_smoother_source"] == "config_file"
        assert "unavailable" in snapshot["velocity_smoother_query_error"]
    requested.clear()
    node.drive.segment_client = object()
    assert build(node)["velocity_smoother_source"] == "inactive_f429"
    assert not requested


def test_runtime_parameter_query_cancels_timeout_and_rejects_unset_response():
    canceled = []
    future = SimpleNamespace(done=lambda: False, cancel=lambda: canceled.append(True))
    client = SimpleNamespace(wait_for_service=lambda **_: True, call_async=lambda _: future)
    node = SimpleNamespace(_wait_future=lambda *_: False)
    query = node_method(
        "_query_runtime_parameters", GetParameters=SimpleNamespace(Request=lambda: SimpleNamespace(names=[])),
        parameter_value_to_python=lambda value: value,
    )
    with pytest.raises(RuntimeError, match="timed out"):
        query(node, client, ("feedback",), "velocity_smoother")
    assert canceled == [True]
    node._wait_future = lambda *_: True
    future.done = lambda: True
    future.result = lambda: SimpleNamespace(values=[None])
    with pytest.raises(RuntimeError, match="unset"):
        query(node, client, ("feedback",), "velocity_smoother")
