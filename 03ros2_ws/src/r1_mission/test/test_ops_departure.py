"""Exercise the real read/clearance path using a deterministic 50 Hz OPS clock."""
import ast
import inspect
import json
import math
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission import mission_drive as md, mission_node as mn
from r1_mission.drive_plan import Field, LateralTravel, Pose
from r1_mission.mission_drive import CorridorStop, DriveError, MissionDrive, Reading
from test_align_only import r1_tour, tour

ZERO = (0., 0., 0.)


@pytest.fixture
def run(monkeypatch):
    t = NS(now=10., zero=[], checks=[], fault="", pose=Pose(.5, .5, 0.), v=ZERO)
    def sleep(dt):
        t.now = round(t.now + dt, 8)
    t.sleep = sleep
    clock = NS(monotonic=lambda: t.now, sleep=sleep)
    monkeypatch.setattr(md, "time", clock)
    monkeypatch.setattr(mn, "time", clock)
    n = t.node = object.__new__(mn.MissionNode)
    d = n.drive = t.drive = object.__new__(MissionDrive)
    n.odom_frame, n.base_frame, n.stage = "odom", "base", "NAVIGATING:QR_SCAN"
    n._ops_lock = threading.Lock()
    n._ops_corrector = NS(initialized=False, transform=None)
    n.ops_local_origin = False
    n._execution_pose_blocker = lambda: t.fault
    n._odometry = n._last_odom_stamp = None
    n._odom_rejection = ""
    d.node = n
    d.stop_reason = lambda: t.fault
    d._publish_stop = lambda: t.zero.append(t.now)
    d._command = lambda *a: pytest.fail("must hold zero")
    d.field = Field(bytes(400), 20, 20, .05, Pose(0., 0., 0.), (.145, .14))
    d.lateral = LateralTravel()
    d.corridor_controller = "ops"
    d._leg_stage = "QR_SCAN"
    d.segment_client, d.deadline = object(), 15.
    t.leg = NS(validate=lambda f, p: t.checks.append(t.now))
    t.stamp = lambda: t.now
    def read():
        stamp = t.stamp()
        if stamp is not None:
            n._odometry = Reading(t.pose, t.v, stamp)
        return n._drive_reading()
    d.read_pose = read
    t.start = lambda: d._wait_fast_start(t.leg)
    return t


@pytest.mark.parametrize("age", [.121, .20, .39, 2., None])
@pytest.mark.parametrize("delay", [.01, .38])
def test_stale_first_sample_restarts_stationary_window(run, age, delay):
    t = run
    t.stamp = lambda: t.now if t.now >= 10.+delay else None if age is None else 10.-age
    result = t.start()
    assert 10.+delay+.20-1e-8 <= result.stamp <= 10.+delay+.26
    assert 0 <= t.now-result.stamp <= .12
    assert len(t.checks) == 1 and t.zero[0] == 10. and t.zero[-1] == t.now


@pytest.mark.parametrize("age", [.16, .41, None])
def test_missing_or_filtered_odom_has_bounded_wait_and_reason(run, age):
    t = run
    t.node._odom_rejection = "duplicate stamp"
    t.stamp = lambda: None if age is None else 10.-age
    with pytest.raises(CorridorStop, match="stale OPS at departure") as exc:
        t.start()
    assert .40-1e-8 <= t.now-10. <= .42+1e-8
    assert "_odom_rejection=duplicate stamp" in str(exc.value)
    assert "age_ms=" in str(exc.value)
    if age is not None:
        assert f"age_ms={(t.now-10.+age)*1000:.0f}" in str(exc.value)
    assert not t.checks and len(t.zero) >= 20


@pytest.mark.parametrize("reason", ["mission canceled", "OPS 定位未就绪"])
def test_stop_reason_ends_wait_immediately(run, reason):
    t = run
    def gap():
        t.fault = reason
        return 9.8
    t.stamp = gap
    with pytest.raises(CorridorStop, match=reason):
        t.start()
    assert t.now <= 10.02 and not t.checks


def test_repeated_stamp_then_80ms_gap_requires_new_window(run):
    t = run
    t.stamp = lambda: 10.10 if 10.10 <= t.now < 10.18 else t.now
    result = t.start()
    assert 10.38 <= result.stamp < 10.46


def test_late_validation_never_releases_old_reading(run):
    t = run
    def validate(f, p):
        t.checks.append(t.now)
        if len(t.checks) == 1:
            t.sleep(.13)
    t.leg.validate = validate
    result = t.start()
    assert len(t.checks) == 2 and t.checks[1] >= t.checks[0]+.33-1e-8
    assert 0 <= t.now-result.stamp <= .12


def test_departure_validation_cannot_outlive_window_or_cancel(run):
    t = run
    t.leg.validate = lambda f, p: t.sleep(1.81)
    with pytest.raises(CorridorStop):
        t.start()
    t.drive._reset_pose_sample()
    t.leg.validate = lambda f, p: setattr(t, "fault", "mission canceled")
    with pytest.raises(CorridorStop, match="mission canceled"):
        t.start()


def test_repeated_transient_gaps_do_not_extend_two_seconds(run):
    t = run
    t.stamp = lambda: t.now if round(100*(t.now-10)) % 24 < 10 else t.now-.15
    with pytest.raises(CorridorStop):
        t.start()
    assert 12. <= t.now <= 12.02 and not t.checks


def test_normal_drive_keeps_strict_age_and_continuity(run):
    t = run
    t.stamp = lambda: t.now-.251
    with pytest.raises(DriveError, match="unavailable or stale"):
        t.drive._read()
    assert not t.zero and t.now == 10.
    t.stamp = lambda: t.now
    t.drive._read()
    t.sleep(.31)
    with pytest.raises(DriveError, match="discontinuity"):
        t.drive._read()
    with pytest.raises(CorridorStop, match="OPS 反馈过期"):
        t.drive._monitor_segments(Reading(t.pose, ZERO, t.now-.251), NS(ops_age_ms=10))


def test_unarmed_planning_waits_for_fresh_pose_without_using_old_leg_deadline(run):
    t = run
    t.drive.deadline = 0.
    t.stamp = lambda: 9.60 if t.now < 10.08 else t.now
    reading, waited = t.drive.departure_pose()
    assert waited and reading.stamp == 10.08 and len(t.zero) == 5
    assert not t.checks and not hasattr(t.drive, "last_reading")
    t.stamp = lambda: 9.5
    with pytest.raises(CorridorStop, match="stale OPS at departure"):
        t.drive.departure_pose()
    assert 10.48 <= t.now <= 10.50
    t.fault = "OPS 定位未就绪"
    with pytest.raises(CorridorStop, match=t.fault):
        t.drive.departure_pose()


def test_discontinuous_pose_still_fails_while_starting(run):
    t = run
    def jump():
        if t.now >= 10.06:
            t.pose = Pose(.32, .5, 0.)
        return t.now
    t.stamp = jump
    with pytest.raises(CorridorStop, match="discontinuity"):
        t.start()
    assert t.now == 10.06 and not t.checks


@pytest.mark.parametrize("case", ["recover", "silent", "cancel", "expire", "blocked", "late"])
def test_f429_upload_boundary_stays_closed_until_authorised(run, case):
    t, d = run, run.drive
    uploads = []
    def upload(leg, timeout):
        uploads.append((t.now, t.now-d.last_reading.stamp))
        raise CorridorStop("end of dry run")
    d.segment_client = NS(upload=upload, cancel=lambda: None)
    d._stopped = lambda: True
    d.path_pub = NS(publish=lambda msg: None)
    d.path_message = lambda poses: None
    d._begin_leg_metrics = lambda stage, poses: None
    d._build_leg_metrics = lambda **kw: {}
    def validate(field, pose):
        t.checks.append(t.now)
        if case == "cancel":
            t.fault = "mission canceled"
        if case == "expire":
            t.sleep(.15)
        if case == "blocked":
            raise ValueError("blocked access")
    def samples():
        return 9.6 if t.now < 10.10 or case == "silent" else t.now
    t.stamp = samples
    if case == "late":
        wait = d._wait_fast_start
        def delayed(leg):
            result = wait(leg)
            t.sleep(.121)
            return result
        d._wait_fast_start = delayed
    leg = NS(stage="QR_SCAN", goal=t.pose, parts=(), poses=lambda: [t.pose],
             start_margin=lambda *a: .004, validate=validate)
    ok, error = d._run_segment_leg(leg, 10., .012, .02)
    assert not ok and t.zero
    if case == "recover":
        assert error == "end of dry run" and len(uploads) == len(t.checks) == 1
        when, age = uploads[0]
        assert 10.30 <= when <= 10.36 and 0 <= age <= .12
    else:
        assert not uploads
        assert {"cancel": "mission canceled", "blocked": "blocked access",
                "silent": "stale OPS", "late": "stale OPS", "expire": "unstable departure"}[case] in error


def test_callback_groups_preserve_depth_and_exclusivity():
    tree = ast.parse(inspect.getsource(mn.MissionNode))
    subs = {node.args[1].value: node for node in ast.walk(tree)
            if isinstance(node, ast.Call) and getattr(node.func, "attr", "") == "create_subscription"
            and isinstance(node.args[1], ast.Constant)}
    groups = {key: next(kw.value.attr for kw in sub.keywords if kw.arg == "callback_group")
              for key, sub in subs.items()}
    private = groups["/odom"]
    assert list(groups.values()).count(private) == 1
    assert groups["/r1/base/pose_valid"] != private
    odom_qos = subs["/odom"].args[3]
    assert isinstance(odom_qos, ast.Call) and getattr(odom_qos.func, "id", "") == "QoSProfile"
    odom_kw = {kw.arg: kw.value for kw in odom_qos.keywords}
    assert isinstance(odom_kw["depth"], ast.Constant) and odom_kw["depth"].value == 1
    assert isinstance(odom_kw["history"], ast.Attribute) and odom_kw["history"].attr == "KEEP_LAST"
    assert isinstance(odom_kw["reliability"], ast.Attribute) and odom_kw["reliability"].attr == "BEST_EFFORT"
    assert subs["/r1/base/pose_valid"].args[3].value == 10
    exclusive = {node.targets[0].attr for node in ast.walk(tree) if isinstance(node, ast.Assign)
                 and isinstance(node.value, ast.Call) and getattr(node.value.func, "id", "") ==
                 "MutuallyExclusiveCallbackGroup"}
    assert private in exclusive and groups["/r1/base/pose_valid"] in exclusive


def message(seq):
    return NS(header=NS(frame_id="odom", stamp=NS(sec=10, nanosec=seq)), child_frame_id="base",
              pose=NS(pose=NS(position=NS(x=.5, y=.5), orientation=NS(x=0., y=0., z=0., w=1.))),
              twist=NS(twist=NS(linear=NS(x=0., y=0.), angular=NS(z=0.))))


def test_start_heading_collects_24_while_transform_is_busy(run):
    t, n = run, run.node
    n._odom_stats = mn._OdomStats()
    n.stage, n.ops_local_origin, n.drive.ops_fast_route = "STARTING", True, True
    n._start_samples = ()
    n.ops_reset_ros_yaw_deg = 0.
    n.selected_zone = 1
    n.mission = NS(start_zones={1: object()})
    n._ops_corrector = NS(reset_to_start_zone=lambda *a: None, transform=NS(as_dict=lambda: {}))
    n._publish_map_to_odom = n._publish_ops_calibration_status = lambda: None
    n.get_logger = lambda: NS(info=lambda line: None)
    snapshots = []
    n.recorder = NS(set_config_snapshot=snapshots.append)
    class BusyTransform:
        def __enter__(self):
            pytest.fail("odometry blocked on map transform")
        def __exit__(self, *args):
            pass
    n._ops_lock = BusyTransform()
    for i in range(120):
        t.sleep(.02)
        frame = message(i)
        frame.pose.pose.position = NS(x=0., y=0.)  # OPS zero at the start-zone origin
        n._on_odom(frame)
    n._ops_lock = threading.Lock()
    n._align_start_heading({})
    start = snapshots[0]["start_heading"]
    assert start["sample_count"] == 24 and start["bias_deg"] == pytest.approx(0.)
    assert start["odom_count"] == start["odom_accepted_count"] == 120
    assert start["odom_max_gap_ms"] == 20.


def test_gap_and_rejection_are_independent_and_reset_per_run(run):
    t, n = run, run.node
    n._odom_stats = mn._OdomStats()
    for gap, seq in ((0, 1), (.02, 1), (.02, 0), (.41, 2), (.02, 3)):
        t.sleep(gap)
        n._on_odom(message(seq))
    stats = n._odom_stats.snapshot()
    assert stats["odom_count"] == 5 and stats["odom_accepted_count"] == 3
    assert stats["odom_rejected_count"] == 2
    assert stats["odom_max_gap_ms"] == 410. and stats["odom_max_valid_gap_ms"] == 450.
    assert stats["odom_max_gap_stage"] == n.stage
    assert stats["odom_last_rejection"] == "out-of-order stamp" and not n._odom_rejection
    t.sleep(.5)
    assert n._odom_stats.snapshot()["odom_age_ms"] == 500.
    n._odom_stats = mn._OdomStats()
    n._on_odom(message(4))
    assert n._odom_stats.snapshot()["odom_max_gap_ms"] == 0.
    assert not n._odom_stats.snapshot()["odom_last_rejection"]


def test_recorder_keeps_last_rejection_after_recovery(r1_tour):
    t, n = r1_tour, r1_tour.n
    n.odom_frame, n.base_frame = "odom", "base"
    n._last_odom_stamp, n._odom_rejection = None, ""
    def setup():
        n._on_odom(message(1))
        t.r.advance(.02)
        n._on_odom(message(1))
        t.r.advance(.39)
        n._on_odom(message(2))
        n._station_samples = t.r.readings
    n._clear_costmaps = setup
    result = n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    end = json.loads(t.report.read_text(encoding="utf8"))["diagnostics"]["end"]
    assert end["odom_count"] == 3 and end["odom_rejected_count"] == 1
    assert end["odom_max_gap_ms"] == 390. and end["odom_max_gap_stage"] == "STARTING"
    assert end["odom_last_rejection"] == "duplicate stamp"
    assert end["actual_valid_mask"] == 15 and "odom_count" not in n._latest_base_diag


def test_r1_departure_and_quantised_align_tour(r1_tour, monkeypatch):
    """Real startup, feedback, arm, stationary gate and station sessions. Simulated legs."""
    t = r1_tour
    n, r = t.n, t.r
    start = NS(x=1.2, y=.3, yaw_deg=90.)
    n.mission.start_zones[1] = start
    n.ops_reset_ros_yaw_deg = start.yaw_deg
    n.ops_local_origin = n.drive.ops_fast_route = True
    n.odom_frame, n.base_frame, n.stage = "odom", "base", "IDLE"
    n._station_samples, n._last_odom_stamp, n._odom_rejection = (), None, ""
    n.drive._motion_stopped = MissionDrive._motion_stopped
    del n._drive_reading  # use the real transform, age check and pose-valid gate
    state = NS(at_origin=True, paused=False, releases=[])
    update = r.update_odom
    def receive():
        last = r.readings[-1]
        # Local OPS origin is the selected zone, with zero map/odom yaw bias.
        p = last.pose
        last.pose = Pose(0., 0., math.pi/2) if state.at_origin else Pose(p.x-start.x, p.y-start.y, p.yaw)
        if state.paused:
            return
        sec, ns = divmod(round(r.time*1e9), 10**9)
        msg = message(ns)
        msg.header.stamp.sec = sec
        msg.pose.pose.position = NS(x=last.pose.x, y=last.pose.y)
        msg.pose.pose.orientation = NS(x=0., y=0., z=math.sin(last.pose.yaw/2), w=math.cos(last.pose.yaw/2))
        vx, vy, wz = last.velocity
        msg.twist.twist = NS(linear=NS(x=vx, y=vy), angular=NS(z=wz))
        n._on_odom(msg)
    def emit():
        update()
        receive()
    receive()
    r.update_odom = emit
    n._clear_costmaps = lambda: r.advance(2.4)
    def axes():
        result = r.axis_feedback()
        z = result["0"]
        z["pos"] = {70.: 69.98, 100.: 99.99, 99.99: 99.98}.get(z["target"], z["pos"])
        return result
    n._read_arm_state = n.arm_executor._read_arm_state = axes
    d = object.__new__(MissionDrive)
    d.node, d.stop_reason, d.read_pose = n, n._drive_stop_reason, n._drive_reading
    d.field, d.lateral, d.corridor_controller = r.field, LateralTravel(), "ops"
    d._leg_stage, d._publish_stop = "QR_SCAN", r.zero
    d.segment_client = n.drive.segment_client = object()
    n.drive.departure_pose = d.departure_pose
    monkeypatch.setattr(md, "time", NS(monotonic=lambda: r.time, sleep=r.advance))
    n._plan_route = lambda *a, **kw: [NS(idx=i, validate=lambda f, p: None) for i in range(8)]
    def drive(leg, *args, **kw):
        if leg.idx == 0:
            state.paused = True
            r.advance(.16)  # first snapshot is too old to authorise a start
            state.paused = False
            now = r.time
            assert now-n._odometry.stamp > .12 and not any(r.vel_out)
            d.deadline = now + 10.
            reading = d._wait_fast_start(leg)
            assert .20 <= r.time-now < .40 and 0 <= r.time-reading.stamp <= .12
            state.releases.append(r.time)
            state.at_origin = False
        return t.run(leg.idx, *args, **kw)
    n.drive.run = drive
    result = n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert len(state.releases) == 1 and len(t.legs) == 8
    assert [v for op, axis, v in t.wire if op == 2 and axis == 0] == [7000]+[10000, 7000, 9999, 7000, 9999, 7000]*2
    assert all((op == 2 and axis in (0, 1, 2)) or (op == 20 and axis == 2) for op, axis, _ in t.wire)
    report = json.loads(t.report.read_text(encoding="utf-8"))
    heading, end = report["config_snapshot"]["start_heading"], report["diagnostics"]["end"]
    assert heading["sample_count"] == 24 and heading["odom_max_gap_ms"] == 20.
    assert 175. <= end["odom_max_gap_ms"] <= 185. and end["odom_rejected_count"] == 0
    assert [e["stage"] for e in report["station_events"] if e["type"] == "ops_update" and e["accepted"]] == [
        "ROUGH_1", "STORAGE_1", "ROUGH_2", "STORAGE_2"]
