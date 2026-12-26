import math
import time
from types import SimpleNamespace

import pytest

from r1_mission import mission_drive
from r1_mission.drive_plan import Field, GoalYawController, LateralTravel, Pose
from r1_mission.mission_drive import CorridorStop, MissionDrive, Reading
from r1_mission.profile_tracker import TrackProfile


def test_f429_arc_stop_keeps_numeric_status_and_failed_sweep(monkeypatch):
    import json
    from r1_interfaces.msg import SegmentStatus
    drive = object.__new__(MissionDrive)
    drive.field = object()
    drive._leg_phase = 'f429_arc'
    drive._fast_frames = []
    pose = Pose(1.88, .31, .27)
    status = SegmentStatus(token=10, tick_ms=400, index=2, progress=.07, cross_track=.006,
                           heading_error=.02, predicted_cross=.009, ops_age_ms=6,
                           pose=list(pose), velocity=[.17, .08, .7], command=[.15, -.03, .6],
                           limit_flags=1)
    reading = Reading(pose, (.16, .09, .65), time.monotonic())
    sweeps = iter((.023, .0197, .031))
    monkeypatch.setattr(mission_drive, 'stopping_clearance', lambda *args, **kwargs: next(sweeps))
    with pytest.raises(CorridorStop, match='19.7'):
        drive._monitor_segments(reading, status)
    frame, = json.loads(json.dumps(drive._fast_frames))
    assert frame['margin_mm'] == 20 and frame['predicted_mm'] == [23., 19.7, 31.]
    assert frame['board_velocity'] == pytest.approx([.17, .08, .7])
    assert frame['board_pose'] == pytest.approx(pose)
    assert frame['speed_limits'] == ['cross_track']


@pytest.mark.parametrize('source', ['rk', 'board'])
def test_f429_rejects_stale_feedback_from_either_end(monkeypatch, source):
    drive = object.__new__(MissionDrive)
    monkeypatch.setattr(mission_drive, 'time', SimpleNamespace(monotonic=lambda: 1.0))
    sample = Reading(Pose(.5, .5, 0.), (0., 0., 0.), .749 if source == 'rk' else 1.)
    with pytest.raises(CorridorStop, match='OPS 反馈过期'):
        drive._monitor_segments(sample, SimpleNamespace(ops_age_ms=121 if source == 'board' else 0))


def test_f429_starts_without_smoother_only_after_fresh_stationary_ops(monkeypatch):
    drive = object.__new__(MissionDrive)
    drive.segment_client = object()
    drive.field = Field(bytes(400), 20, 20, .05, Pose(0., 0., 0.), (.145, .14))
    drive.deadline = 14.
    t = [10.]
    monkeypatch.setattr(mission_drive, 'time', SimpleNamespace(
        monotonic=lambda: t[0], sleep=lambda dt: t.__setitem__(0, t[0]+dt)))
    drive._publish_stop = lambda: None
    drive._read_corridor = lambda **kw: Reading(
        Pose(.5, .5, 0.), (.03 if t[0] < 10.1 else 0., 0., 0.), t[0])
    sample = drive._wait_fast_start(SimpleNamespace(validate=lambda *args: None))
    assert 10.30 <= sample.stamp < 10.36
    drive._read_corridor = lambda **kw: sample
    with pytest.raises(CorridorStop, match='stale OPS'):
        drive._wait_fast_start(SimpleNamespace(validate=lambda *args: None))


def stopped_drive(pose):
    drive = object.__new__(MissionDrive)
    drive.goal_yaw = GoalYawController()
    drive.settled = False
    drive.deadline = time.monotonic() + 1.0
    drive._read = lambda check=True: Reading(pose, (0.0, 0.0, 0.0), 1.0)
    drive._publish_stop = lambda: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not publish another stop")
    )
    drive._stopped = lambda: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not run the stop dwell")
    )
    drive._command = lambda *_: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not command motion")
    )
    return drive


def test_dock_is_a_noop_when_already_stopped_at_target():
    target = Pose(1.2, 0.3, math.radians(90.0))
    drive = stopped_drive(target)
    drive._dock(target, False)
    assert drive.settled


def test_dock_sequence_does_not_stop_at_a_completed_terminal_pose():
    target = Pose(1.2, 0.3, math.radians(90.0))
    drive = stopped_drive(target)
    drive._dock_sequence((target,), False)
    assert drive.settled


def test_track_profile_ignores_ops_velocity_spikes():
    radius = 0.50
    poses = tuple(
        Pose(
            radius * math.sin(distance / radius),
            radius * (1.0 - math.cos(distance / radius)),
            distance / radius,
        )
        for distance in (index * 0.005 for index in range(158))
    )
    pose = Pose(
        radius * math.sin(0.20 / radius),
        radius * (1.0 - math.cos(0.20 / radius)),
        0.20 / radius,
    )
    quiet = TrackProfile(poses, vx_max=0.40, wz_curve=1.0)
    spiking = TrackProfile(poses, vx_max=0.40, wz_curve=1.0)

    expected = quiet.command(pose, 0.0)
    actual = spiking.command(pose, 1.5)

    assert actual == pytest.approx(expected)


def test_goal_yaw_controller_keeps_turn_sign_across_180_boundary():
    ctrl = GoalYawController()
    ctrl.reset(0.0)
    first = ctrl.command(math.radians(179.9), 0.0, 0.0)
    second = ctrl.command(math.radians(-179.9), 0.0, 0.02)
    assert first < 0.0 and second < 0.0


@pytest.mark.parametrize("low_for", [.08, 3.])
def test_clearance_dip_can_only_be_waited_out_while_stopped(monkeypatch, low_for):
    drive = object.__new__(MissionDrive)
    drive.field = Field(bytes(400), 20, 20, .05, Pose(0., 0., 0.), (.145, .14))
    drive.corridor_controller = "ops"
    drive._leg_stage = "QR_SCAN"
    drive._smoothed_history = ()
    drive.stop_reason = lambda: ""
    drive.lateral = LateralTravel()
    drive.deadline = 4.
    now = [0.]
    outputs = []
    zero = (0., 0., 0.)
    drive._publish_stop = lambda: outputs.append(zero)
    drive._command = lambda *args: pytest.fail("motion while waiting")
    clock = SimpleNamespace(monotonic=lambda: now[0], sleep=lambda dt: now.__setitem__(0, now[0]+dt))
    monkeypatch.setattr(mission_drive, "time", clock)
    def sample():
        drive._smoothed_history = (*drive._smoothed_history[-15:], (now[0], zero))
        return Reading(Pose(.15, .1489 if now[0] < low_for else .15, math.pi/2), zero, now[0])
    drive.read_pose = sample
    leg = SimpleNamespace(validate=lambda field, pose: None)
    if low_for < 1.:
        result = drive._wait_fast_start(leg)
        assert result.stamp >= low_for + .20 - 1e-9
        assert drive.field.clearance(result.pose) >= .004
    else:
        with pytest.raises(CorridorStop, match="unstable departure"):
            drive._wait_fast_start(leg)
    assert outputs and all(v == zero for v in outputs)
    drive.read_pose = lambda: Reading(Pose(.15, .1489, math.pi/2), zero, now[0])
    with pytest.raises(CorridorStop, match="clearance"):
        drive._read_corridor()
    drive.read_pose = lambda: Reading(Pose(.15, .1489, math.pi/2), (.02, 0., 0.), now[0])
    with pytest.raises(CorridorStop, match="clearance"):
        drive._read_corridor(waiting_at_start=True)


@pytest.mark.parametrize('initial_age', [None, .03, 12.0])
@pytest.mark.parametrize('scenario', ['reboot', 'missing', 'nonzero', 'stale_ops', 'cancel'])
def test_departure_after_lower_restart_uses_new_feedback(monkeypatch, initial_age, scenario):
    drive = object.__new__(MissionDrive)
    drive.field = Field(bytes(400), 20, 20, .05, Pose(0., 0., 0.), (.145, .14))
    drive.corridor_controller = 'ops'
    drive._leg_stage = 'QR_SCAN'
    drive.lateral = LateralTravel()
    drive.deadline = 14.
    zero = (0., 0., 0.)
    old = () if initial_age is None else tuple(
        (10. - initial_age - i*.04, zero) for i in range(10, -1, -1))
    drive._smoothed_history = old
    tick = [0]
    now = lambda: 10. + .02*tick[0]
    def advance(dt):
        assert dt == .02
        tick[0] += 1
    monkeypatch.setattr(mission_drive, 'time', SimpleNamespace(monotonic=now, sleep=advance))
    drive.stop_reason = lambda: 'mission canceled' if scenario == 'cancel' and tick[0] >= 2 else ''
    drive._publish_stop = lambda: None
    drive._command = lambda *args: pytest.fail('motion before departure')
    def read():
        if tick[0] >= 6 and tick[0] % 2 == 0 and scenario != 'missing':
            value = (.02, 0., 0.) if scenario == 'nonzero' and tick[0] == 12 else zero
            drive._smoothed_history = (*drive._smoothed_history[-15:], (now(), value))
        return Reading(Pose(.5, .5, 0.), zero, now() - (.16 if scenario == 'stale_ops' else 0.))
    drive.read_pose = read
    leg = SimpleNamespace(validate=lambda field, pose: None)
    errors = {'missing': '/cmd_vel', 'stale_ops': 'stale OPS', 'cancel': 'mission canceled'}
    if scenario in errors:
        with pytest.raises(CorridorStop, match=errors[scenario]):
            drive._wait_fast_start(leg)
        assert tick[0] <= 21
    else:
        reading = drive._wait_fast_start(leg)
        assert reading.stamp >= (10.48 if scenario == 'nonzero' else 10.32)
        assert reading.stamp < 10.7


def test_segment_client_never_starts_on_foreign_or_old_feedback(monkeypatch):
    from r1_mission import segment_client as sc
    from r1_interfaces.msg import SegmentStatus, SegmentCommand
    now = [1.]
    monkeypatch.setattr(sc, 'time', SimpleNamespace(
        monotonic=lambda: now[0], monotonic_ns=lambda: round(now[0]*1e9)))
    sent = []
    node = SimpleNamespace(
        create_publisher=lambda *a: SimpleNamespace(publish=sent.append),
        create_subscription=lambda *a, **kw: None)
    client = sc.SegmentClient(node, lambda: SimpleNamespace(tx=0.,ty=0.,dyaw=0.), None)
    part = SimpleNamespace(kind='turn', points=[Pose(1.,2.,0.), Pose(1.,2.,-math.pi/2)],
                           initial=0., peak=1., final=0., acceleration=2.)
    client.upload(SimpleNamespace(parts=[part]), 10.)
    assert sent[0].parts[0].sweep == pytest.approx(-math.pi/2)
    token = sent[0].token
    def feed(owner, tick, state):
        client._feedback(SegmentStatus(token=owner, tick_ms=tick, state=state,
                                       count=1, index=0, ops_age_ms=10))
        return client.poll(now[0])
    assert feed(0, 50, SegmentStatus.READY) is None
    feed(token, 50, SegmentStatus.READY)
    assert sent[-1].action == SegmentCommand.START
    feed(token, 100, SegmentStatus.RUNNING)
    assert feed(token, 90, SegmentStatus.READY).state == SegmentStatus.RUNNING
    now[0] += .21
    with pytest.raises(ValueError, match='状态中断'):
        feed(token, 100, SegmentStatus.RUNNING)
    client.cancel()
    assert [m.action for m in sent] == [SegmentCommand.UPLOAD, SegmentCommand.START,
                                        SegmentCommand.CANCEL]
    with pytest.raises(ValueError, match='取消'):
        feed(token, 200, SegmentStatus.DONE)


@pytest.mark.parametrize("right", [True, False])
def test_fixed_arc_departure_only_allows_receding_wall_and_fresh_mcu(monkeypatch, right):
    from r1_mission.fast_route import FastLeg, motion
    field = Field(bytes(240*240),240,240,.01,Pose(0.,0.,0.),(.145,.14))
    start = Pose(2.25 if right else .15,.15,math.pi/2)
    direction = -1 if right else 1
    end = Pose(start.x+direction*.09,.3,start.yaw)
    leg = FastLeg("QR_SCAN",start,end,(motion("zone",(start,end),.18,.54),),True)
    worst = Pose(start.x-direction*.002,.148,start.yaw+math.radians(.5))
    leg.validate(field,worst)
    assert .0015 < field.clearance(worst) < .004
    assert leg.start_margin(worst,(-.008,0.,0.)) == .004
    assert leg.start_margin(end) == .004
    drive = object.__new__(MissionDrive)
    drive._segment_leg = leg
    drive._leg_phase = "f429_zone"
    drive._leg_stage = "QR_SCAN"
    drive._fast_frames = []
    drive.field = field
    drive._wheel_progress = SimpleNamespace(update=lambda *args:None)
    monkeypatch.setattr(mission_drive, "time", SimpleNamespace(monotonic=lambda:1.))
    pose = Pose(2.2506,.1499,start.yaw) if right else Pose(.1493,.1499,start.yaw+.001745)
    velocity = (-.000031,-.00466,-.04245) if right else (.000016,.002,.03491)
    reading = Reading(pose,velocity,.866)
    status = SimpleNamespace(ops_age_ms=22,index=0,pose=pose,velocity=velocity,
        command=(.055,-direction*.03,0.),tick_ms=450,token=5,progress=0.,
        heading_error=0.,cross_track=0.,predicted_cross=0.,limit_flags=0)
    drive._monitor_segments(reading,status)
    frame = drive._fast_frames[-1]
    assert frame["rk_age_ms"] == 134 and min(frame["predicted_mm"]) < 4.
    assert frame["margin_mm"] == 1.5
    status.command=(-.05,0.,0.)
    with pytest.raises(CorridorStop,match="净空"):
        drive._monitor_segments(reading,status)
    drive._leg_stage = "RETURN_TO_START"
    status.command=(.05,0.,0.)
    with pytest.raises(CorridorStop,match="净空"):
        drive._monitor_segments(reading,status)


def test_f429_odometry_gap_scales_only_with_fresh_samples():
    drive = object.__new__(MissionDrive)
    drive.segment_client = object()
    drive.lateral = LateralTravel()
    drive._reason = lambda:""
    drive.last_reading = Reading(Pose(0.,0.,0.),(.774,0.,0.),1.)
    drive.read_pose = lambda:Reading(Pose(.071,0.,0.),(.774,0.,0.),1.092)
    drive._read()
    for x,t in ((.28,1.112),(.074,1.41)):
        drive.read_pose = lambda:Reading(Pose(x,0.,0.),(.774,0.,0.),t)
        with pytest.raises(mission_drive.DriveError,match="discontinuity"):
            drive._read()


def test_broad_phase_preserves_all_sampled_braking_distances():
    import random
    rng = random.Random(2940)
    field = Field(bytes(240*240),240,240,.01,Pose(0.,0.,0.),(.145,.14))
    field.boxes = [(x,y,.225,.225) for x in (.775,1.625) for y in (.775,1.625)]
    original = SimpleNamespace(clearance=field.clearance,sweep_clearance=field.sweep_clearance)
    for _ in range(250):
        p = Pose(rng.uniform(.15,2.25),rng.uniform(.15,2.25),rng.uniform(-math.pi,math.pi))
        v = (rng.uniform(-1.,1.),rng.uniform(-.5,.5),rng.uniform(-3.2,3.2))
        full = mission_drive.stopping_clearance(original,p,v,f429=True)
        assert mission_drive.stopping_clearance(field,p,v,f429=True) == pytest.approx(full,abs=1e-10)


def test_fixed_heading_signed_sweep_unchanged_through_upload():
    from r1_mission.segment_client import make_upload
    from r1_mission.fast_route import FastLeg,motion
    for sign in (-1,1):
        a,b=Pose(0.,0.,math.pi),Pose(.24,sign*.24,math.pi)
        arc=motion("arc",(a,b),.42,.8,.42,.42,sweep=sign*math.pi/2)
        part,=make_upload(FastLeg("test",a,b,(arc,),True),
                          SimpleNamespace(tx=0.,ty=0.,dyaw=0.),1,8.).parts
        assert part.kind==2 and part.start[2]==part.end[2]
        assert part.sweep==pytest.approx(sign*math.pi/2)
