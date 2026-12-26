"""Offline contract tests for the F429 model and progress-based tracker."""
import math
from types import SimpleNamespace

import pytest

from r1_mission.drive_plan import Pose, wrap
from r1_mission.fast_route import FastLeg, FastTracker, motion, predict
from r1_mission.ops_arc import LaneEntry
from r1_mission.wheel_model import (
    MAX_RPM, MOTOR_RAMP, PER_RPM, UPDATE_S, WheelModel, allocate, body, ramp, rpm, targets,
)


ORIGIN = Pose(0., 0., 0.)
ZERO = (0., 0., 0.)


@pytest.mark.parametrize('cmd', [(.6,0,0), (0,.08,0), (0,0,-1.8), (-.2,.03,1.1)])
def test_wheel_inversion_and_saturation(cmd):
    assert body(rpm(cmd)) == pytest.approx(cmd)
    assert max(map(abs,targets((.6,.1,2.7)))) == MAX_RPM


def test_physical_wheel_order_and_axis_signs():
    assert [math.copysign(1., w) for w in rpm((0.,.1,0.))] == [-1,1,-1,1]
    assert [math.copysign(1., w) for w in rpm((0.,0.,1.))] == [-1,1,1,-1]


def test_task_and_motor_clocks_and_reversal():
    plant = WheelModel()
    for tick in range(10):
        plant.step(tick*.005,.005,(.6,0.,0.))
    assert plant.target == (60.,)*4
    assert plant.sent == (20.,)*4
    assert plant.actual == (20.,)*4
    plant.step(.05,.005,(.6,0.,0.))
    assert plant.sent == (60.,)*4
    assert plant.actual == pytest.approx((22.7,)*4)
    assert ramp(4.,-10.,12.) == 0.
    assert ramp(-3.,10.,12.) == 0.


def test_correction_priority_and_no_forced_acceleration_on_stop():
    cmd, reason = allocate((1.,.08,1.6), (1.,.08,1.6))
    assert cmd[1:] == (.08,1.6) and cmd[0] < 1.
    assert reason == 'wheel_speed'
    assert max(map(abs,rpm(cmd))) <= MAX_RPM + 1e-8
    cmd, reason = allocate((.6,0.,.2), ZERO)
    assert reason == 'wheel_slew'
    assert cmd[2] == .2
    assert max(map(abs, rpm(cmd))) <= MOTOR_RAMP*UPDATE_S + 1e-8
    assert allocate(ZERO, (.6,0.,1.))[0] == ZERO


@pytest.mark.parametrize('kind', ['line','reverse','turn'])
def test_inverse_trapezoid(kind):
    end = Pose(-1. if kind=='reverse' else 1.,0.,math.pi/2 if kind=='turn' else 0.)
    part = motion(kind, (ORIGIN,end), .6, 1.15, .04, .12)
    for i in range(101):
        t = part.duration * i/100
        assert part.time_at(part.progress(t)) == pytest.approx(t,abs=1e-8)


def test_stalled_robot_does_not_advance_reference_and_projection_is_local():
    end = Pose(1.,0.,0.)
    part = motion('line', (ORIGIN,end),.6,1.15)
    assert part.project(end, .2) == pytest.approx(.38)
    tracker = FastTracker(FastLeg('line',ORIGIN,end,(part,)),SimpleNamespace(permits=lambda *_:True))
    for i in range(50):
        stamp = .02*i
        read = SimpleNamespace(pose=ORIGIN, velocity=ZERO, stamp=stamp)
        cmd = tracker.command(read, [(stamp,ZERO)])
        assert tracker.elapsed < .001 and 0 < cmd[0] < .04
    read = SimpleNamespace(pose=Pose(.08,.004,0.), velocity=ZERO, stamp=1.)
    tracker.command(read, [(1., ZERO)])
    assert tracker.metrics['progress_m'] == pytest.approx(.08)
    assert tracker.metrics['cte_mm'] == pytest.approx(-4.)


@pytest.mark.parametrize("sign", [-1, 1])
def test_station_brakes_before_crossing_and_does_not_reverse_on_forecast(sign, monkeypatch):
    from r1_mission import fast_route
    end = Pose(1., 0., 0.)
    part = motion('line', (ORIGIN, end), .60, 1.15)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), SimpleNamespace(permits=lambda *_:True))
    tracker.elapsed = part.duration
    read = SimpleNamespace(pose=Pose(1., .012*sign, 0.), velocity=(0., -.1*sign, 0.), stamp=1.)
    monkeypatch.setattr(fast_route, 'predict', lambda *_: Pose(1., -.005*sign, 0.))
    assert tracker.command(read, [(1., ZERO)]) == ZERO
    monkeypatch.setattr(fast_route, 'predict', lambda *_: read.pose)
    read.velocity = ZERO
    read.stamp += .02
    assert tracker.command(read, [(read.stamp, ZERO)])[1] == pytest.approx(-.018*sign)
    read.pose = Pose(1., .002*sign, 0.)
    read.stamp += .02
    assert tracker.command(read, [(read.stamp, ZERO)])[1] == pytest.approx(-.006*sign)
    read.pose = Pose(1., .001*sign, 0.)
    read.stamp += .02
    assert tracker.command(read, [(read.stamp, ZERO)]) == ZERO


@pytest.mark.parametrize("kind,sign", [('line', 1), ('reverse', -1)])
def test_last_straight_brakes_with_margin_and_preserves_travel_sign(kind, sign):
    end = Pose(sign, 0., 0.)
    part = motion(kind, (ORIGIN, end), .45, 1.15)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), SimpleNamespace(permits=lambda *_:True))
    tracker.elapsed = part.time_at(.94)
    read = SimpleNamespace(pose=Pose(.94*sign, .014, 0.), velocity=ZERO, stamp=1.)
    x,y,_ = tracker.command(read, [(.85,ZERO), (.95,ZERO), (1.,ZERO)])
    assert 0. < sign*x <= math.sqrt(.045**2 + 1.8*.06) - .045 + 1e-8
    assert -.025 <= y < 0.


def test_prediction_rejects_future_and_reordered_history():
    with pytest.raises(ValueError,match='missing'):
        predict(ORIGIN,1.,[(1.1,ZERO)])
    with pytest.raises(ValueError,match='invalid'):
        predict(ORIGIN,1.,[(.99,ZERO),(.97,ZERO)])


def test_dwell_requires_full_stopped_window_without_filling_a_gap():
    history = [(.0, ZERO), (.05, ZERO), (.9, ZERO), (.95, ZERO), (1., ZERO)]
    with pytest.raises(ValueError, match='invalid smoother history'):
        predict(ORIGIN, 1., history)
    assert not FastTracker.rest_history_ready(history, 1.)
    history.extend([(1.05,ZERO), (1.10,ZERO), (1.15,ZERO)])
    assert FastTracker.rest_history_ready(history, 1.16)
    assert predict(ORIGIN, 1.16, history) == ORIGIN
    assert not FastTracker.rest_history_ready(history, 1.35)
    history[-2] = (1.10,(0.,.01,0.))
    assert not FastTracker.rest_history_ready(history, 1.16)
    assert not FastTracker.rest_history_ready([(2.,ZERO)], 1.)


def test_pivot_needs_settled_translation_then_does_not_freeze_during_drift():
    start = Pose(-1., 0., 0.)
    end = Pose(0., 0., math.pi)
    line = motion('line', (start, ORIGIN), .6, 1.15)
    pivot = motion('turn', (ORIGIN, end), 1.2, 2.2)
    field = SimpleNamespace(permits=lambda *_: True)
    tracker = FastTracker(FastLeg('QR_SCAN', start, end, (line, pivot)), field)
    tracker.elapsed = gate = line.duration+1e-7
    for i in range(12):
        stamp = 1.+.02*i
        read = SimpleNamespace(pose=ORIGIN, velocity=(.04,0.,0.) if i<6 else ZERO, stamp=stamp)
        tracker.command(read, [(stamp,ZERO)])
        if i<11:
            assert tracker.elapsed == gate
            assert tracker.metrics['limit']=='pivot_settle'
    read.stamp += .02
    cmd = tracker.command(read, [(read.stamp,ZERO)])
    assert cmd[2]*wrap(end.yaw)>0
    assert tracker.elapsed == pytest.approx(line.duration)
    tracker.elapsed = line.duration+.8
    read.pose = pivot.sample(.8)._replace(x=.008)
    read.stamp += .02
    cmd = tracker.command(read, [(read.stamp,ZERO)])
    assert tracker.elapsed == pytest.approx(line.duration+.8)
    assert cmd[2]*wrap(end.yaw)>0
    read.pose = read.pose._replace(yaw=read.pose.yaw+.45)
    read.stamp += .02
    with pytest.raises(ValueError, match='lost path'):
        tracker.command(read, [(read.stamp,ZERO)])


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('lead,scale', [(.0041,0.), (.0025,.50), (.001,1.)])
def test_combined_turn_sync_keeps_translation_interlock(sign,lead,scale):
    target = Pose(.068, 0., sign * math.pi/2)
    turn = motion('turn', (ORIGIN, target), 1.68, 3.8)
    tracker = FastTracker(FastLeg('STORAGE_2', ORIGIN, target, (turn,)), None)
    tracker.elapsed = turn.duration / 2
    pose = turn.sample(tracker.elapsed)
    history = [(1., (0.,0.,sign*1.2))]
    pending = predict(ORIGIN, 1., history, ZERO)
    read = SimpleNamespace(pose=pose._replace(x=pose.x-lead, yaw=pose.yaw-pending.yaw),
                           velocity=ZERO, stamp=1.)
    tracker.last = .98
    cmd = tracker.command(read, history)
    assert tracker.elapsed == pytest.approx(turn.duration/2)
    assert tracker.metrics['sync_error_mm'] == pytest.approx(lead*1000.)
    assert tracker.metrics['shift_fraction'] == pytest.approx(.5-lead/target.x)
    assert tracker.metrics['remaining_yaw_rad'] == pytest.approx(target.yaw-read.pose.yaw)
    assert tracker.metrics['pending_yaw_rad'] == pytest.approx(pending.yaw)
    assert sign*cmd[2] == pytest.approx(min(1.22, turn.peak*scale))
    assert cmd[0] > 0 or sign*cmd[1] < 0


def test_recovery_only_advances_while_converging_and_has_hard_limits():
    lane = LaneEntry()
    for i in range(31):
        stamp = .02*i
        assert not lane.ready(1,ORIGIN,Pose(.13,.020-.01*stamp,0.), ZERO,stamp)
        if i == 10:
            assert lane.recovery_cap(.13,stamp) == 0.
        if i >= 16:
            assert 0 < lane.recovery_cap(.13,stamp) <= .09
    with pytest.raises(ValueError,match='220 mm'):
        lane.recovery_cap(.220,.60)
    with pytest.raises(ValueError,match='2.5 s'):
        lane.recovery_cap(.16,2.5)


def test_nonconverging_error_stops_after_half_second():
    lane = LaneEntry()
    for i in range(26):
        assert not lane.ready('exit',ORIGIN,Pose(.13,.010,0.),ZERO,i*.02)
    with pytest.raises(ValueError,match='500 ms'):
        lane.recovery_cap(.13,.5)


def test_half_turn_brakes_on_planned_branch_across_pi():
    start = Pose(0., 0., math.pi)
    part = motion('turn', (start, ORIGIN), 2.4, 3.8)
    tracker = FastTracker(FastLeg('pivot', start, ORIGIN, (part,)), None)
    direction = math.copysign(1., wrap(part.sample(.1).yaw - start.yaw))
    pose = start._replace(yaw=wrap(start.yaw - direction * .001))
    read = SimpleNamespace(pose=pose, velocity=ZERO, stamp=1.)
    assert tracker.command(read, [(1., ZERO)])[2] * direction > 0.


def test_delay_window_does_not_turn_a_ramp_into_a_weak_wheel():
    tracker = FastTracker(FastLeg('test', ORIGIN, ORIGIN, ()), None)
    history = [(i*.05, (.06*i, .004*i, .01*i)) for i in range(7)]
    tracker._straight_bias(0, .30, (.12, .008, .0202), history, .02)
    assert tracker.turn_bias == tracker.side_bias == 0.
    assert tracker.speed_gain == 1.


def test_imbalance_compensation_is_bounded_and_resets_at_next_straight():
    tracker = FastTracker(FastLeg('test', ORIGIN, ORIGIN, ()), None)
    history = [(i*.05, (.40, 0., 0.)) for i in range(7)]
    for _ in range(30):
        tracker._straight_bias(1, .30, (.43, .03, -.10), history, .02)
    assert 0. < tracker.side_bias <= .04
    assert -.15 <= tracker.turn_bias < 0.
    assert tracker.speed_gain == pytest.approx(1.075)
    tracker._straight_bias(2, .30, ZERO, history, .02)
    assert tracker.turn_bias == tracker.side_bias == 0.
    assert tracker.speed_gain == 1.


def test_recent_gap_cancels_permission_to_extend_recovery():
    gate = LaneEntry()
    for i in range(18):
        gate.ready(1, ORIGIN, Pose(.13, .016-.0002*i, 0.), ZERO, i*.02)
    assert gate.recovery_cap(.13, .34) > 0.
    gate.ready(1, ORIGIN, Pose(.13, .011, 0.), ZERO, .44)
    assert gate.recovery_cap(.13, .44) == 0.


@pytest.mark.parametrize("axis", [1, 2])
def test_only_reversing_bias_damps_the_following_straight(axis):
    end = Pose(2., 0., 0.)
    part = motion('line', (ORIGIN, end), .60, 1.15)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), SimpleNamespace(permits=lambda *_:True))
    history = [(i*.05, (.32, 0., 0.)) for i in range(7)]
    measured = [.32, 0., 0.]
    for sign in (1., -1.):
        measured[axis] = sign * (.012 if axis == 1 else .04)
        for _ in range(12):
            tracker._straight_bias(0, .30, measured, history, .02)
        assert tracker.damp_tracking == (sign < 0.)
    tracker.elapsed = part.time_at(.5)
    read = SimpleNamespace(pose=Pose(.5, .012, 0.), velocity=(.32, 0., 0.), stamp=.30)
    vx, vy, _ = tracker.command(read, history)
    assert 0. < vx <= .32
    assert -.018 <= vy < 0.
    read.pose = Pose(.5, .025, 0.)
    with pytest.raises(ValueError, match='lost path'):
        tracker.command(read, history)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_amplified_steering_is_distinct_from_opposing_slip(sign):
    tracker = FastTracker(FastLeg('test', ORIGIN, ORIGIN, ()), None)
    history = [(i*.05, (.12, .016*sign, .5)) for i in range(7)]
    tracker._arc_slip(.30, -.040*sign, history, .02)
    assert not tracker.damp_tracking
    tracker._arc_slip(.30, .032*sign, history, .02)
    assert not tracker.damp_tracking
    history = [(i*.05, (.12, -.016*sign, .5)) for i in range(13)]
    tracker._arc_slip(.60, -.032*sign, history, .02)
    assert tracker.damp_tracking


@pytest.mark.parametrize("sign", [-1., 1.])
def test_combined_turn_limits_yaw_when_rotation_lags(sign):
    end = Pose(.05, 0., sign*math.pi/2)
    part = motion('turn', (ORIGIN, end), 2.4, 3.8)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), None)
    tracker.elapsed = part.duration/2
    pose = part.sample(tracker.elapsed)
    read = SimpleNamespace(pose=pose._replace(yaw=pose.yaw-sign*.08), velocity=ZERO, stamp=1.)
    cmd = tracker.command(read, [(1., ZERO)])
    assert tracker.metrics['slow_turn']
    assert tracker.elapsed == pytest.approx(part.time_at(part.length/2-.08))
    assert 0. < sign*cmd[2] <= 1.15


def test_delayed_combined_turn_keeps_the_slow_end_of_the_ramp():
    end = Pose(.05, 0., math.pi/2)
    part = motion('turn', (ORIGIN, end), 2.4, 3.8)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), None)
    tracker.last = .98
    tracker.elapsed = part.duration - .15
    read = SimpleNamespace(pose=part.sample(tracker.elapsed), velocity=ZERO, stamp=1.)
    cmd = tracker.command(read, [(1., ZERO)])
    assert tracker.elapsed == pytest.approx(part.duration - .15)
    assert 0. < cmd[2] < 1.05


@pytest.mark.parametrize('kind', ['zone', 'turn'])
def test_stalled_profile_cannot_run_ahead_of_ops_or_finish_on_elapsed_time(kind):
    end = Pose(.068, 0., math.pi/2 if kind=='turn' else 0.)
    part = motion(kind, (ORIGIN, end), 1.68, 3.8)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), None)
    tracker.elapsed = part.duration/2
    pose = part.sample(tracker.elapsed)
    for i in range(110):
        read = SimpleNamespace(pose=pose, velocity=ZERO, stamp=.02*i)
        cmd = tracker.command(read, [(read.stamp, ZERO)])
        assert tracker.metrics['fraction'] == pytest.approx(.5)
        assert tracker.elapsed == pytest.approx(part.duration/2)
        assert cmd[2 if kind=='turn' else 0] > 0.


def test_damping_releases_only_after_a_continuous_quiet_straight():
    end = Pose(2., 0., 0.)
    line = motion('line', (ORIGIN, end), .60, 1.15)
    field = SimpleNamespace(permits=lambda *_: True)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (line,)), field)
    tracker.damp_tracking = True
    for i in range(40):
        tracker._recover_speed(.02, .006 if i % 10 == 0 else 0., 0., (.25,0.,0.))
        assert tracker.damping == 1.
    for i in range(65):
        previous = tracker.damping
        tracker._recover_speed(.02, 0., 0., (.25,0.,0.))
        assert previous-.026 <= tracker.damping <= previous
    assert not tracker.damp_tracking and tracker.high_response


@pytest.mark.parametrize('sign', [-1, 1])
def test_damped_station_turn_shares_braking_with_translation(sign):
    end = Pose(.068, 0., sign*math.pi/2)
    part = motion('turn', (ORIGIN, end), 1.68, 3.8)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), None)
    tracker.damp_tracking = True
    tracker.elapsed = part.time_at(part.length-.15)
    read = SimpleNamespace(pose=part.sample(tracker.elapsed), velocity=ZERO, stamp=1.)
    cmd = tracker.command(read, [(1., ZERO)])
    assert 0. < sign*cmd[2] <= math.sqrt(.24**2 + 4.8*.15) - .24 + 1e-9


def test_damped_tight_arc_distinguishes_velocity_noise_from_growing_error():
    end = Pose(.24, .24, math.pi/2)
    arc = motion('arc', (ORIGIN, end), .12, .13, .04, .09)
    field = SimpleNamespace(clearance=lambda _: .06, sweep_clearance=lambda *_: .06)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (arc,)), field)
    tracker.damp_tracking = True
    tracker.last = 0.
    tracker.elapsed = arc.duration/2
    mid = arc.sample(tracker.elapsed)
    for i in range(1, 31):
        stamp = .02*i
        read = SimpleNamespace(pose=mid, velocity=(0., .010*(-1)**i, 0.), stamp=stamp)
        tracker.command(read, [(stamp-.05*k, ZERO) for k in range(6, -1, -1)])
    assert tracker.arc_cap == pytest.approx(.09)
    read = SimpleNamespace(pose=mid._replace(y=mid.y+.009), velocity=ZERO, stamp=.62)
    tracker.command(read, [(.62,ZERO)])
    assert .04 < tracker.arc_cap < .09


@pytest.mark.parametrize('sign', [-1, 1])
def test_return_limits_both_axes_before_the_edge(sign):
    start = Pose(.24 if sign==1 else 2.16, .25, math.pi/2)
    goal = Pose(start.x - sign*.09, .15, math.pi/2)
    part = motion('zone', (start, goal), .115, .48)
    tracker = FastTracker(FastLeg('RETURN_TO_START', start, goal, (part,)), None)
    tracker.damp_tracking = True
    tracker.elapsed = part.time_at(.6*part.length)
    read = SimpleNamespace(pose=part.sample(tracker.elapsed), velocity=ZERO, stamp=1.)
    vx,vy,_ = tracker.command(read, [(1.,ZERO)])
    assert -.055 <= vx < 0.
    assert 0. < sign*vy <= .041/1.30 + 1e-8


@pytest.mark.parametrize('sign', [-1, 1])
def test_return_holds_near_wall_axis_while_finishing_other_axis(sign):
    start = Pose(.24 if sign==1 else 2.16, .25, math.pi/2)
    goal = Pose(start.x - sign*.09, .15, math.pi/2)
    part = motion('zone', (start, goal), .115, .48)
    tracker = FastTracker(FastLeg('RETURN_TO_START', start, goal, (part,)), None)
    read = SimpleNamespace(pose=goal._replace(x=goal.x+sign*.008,y=.151), velocity=ZERO, stamp=1.)
    vx,vy,_ = tracker.command(read, [(1.,ZERO)])
    assert abs(vx)<1e-7 and sign*vy>.005
    assert tracker.elapsed < part.duration
    read.pose = goal
    read.stamp += .02
    tracker.command(read, [(read.stamp,ZERO)])
    assert tracker.elapsed == part.duration
