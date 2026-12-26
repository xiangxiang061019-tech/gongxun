"""Geometric and actuator invariants for fast-route quarter turns."""
from types import SimpleNamespace
import math

import pytest

from r1_mission import fast_route as route
from r1_mission.drive_plan import Pose, wrap
from r1_mission.fast_route import FastLeg, FastTracker, motion

ZERO = (0., 0., 0.)


def fillet(sign=1, heading=0.):
    radius = .24*sign
    end = wrap(heading + sign*math.pi/2)
    a = Pose(.2, .7, heading)
    b = Pose(a.x + radius*(math.sin(end)-math.sin(heading)),
             a.y - radius*(math.cos(end)-math.cos(heading)), end)
    return motion('arc', (a,b), .12, .13, .12, .09)


@pytest.mark.parametrize('sign,heading', [(1,0.),(-1,0.),(1,2.8),(-1,-2.8)])
def test_arc_projection_and_reference_use_circle_even_across_pi(sign,heading):
    arc = fillet(sign,heading)
    assert arc.length == pytest.approx(.24*math.pi/2)
    assert arc.point_at(arc.length)==pytest.approx(arc.points[-1])
    for f in (.1,.5,.9):
        s = f*arc.length
        p = arc.point_at(s)
        assert wrap(p.yaw-heading) == pytest.approx(f*sign*math.pi/2)
        off = p._replace(x=p.x-.012*math.sin(p.yaw),y=p.y+.012*math.cos(p.yaw))
        assert arc.project(off,s+.02) == pytest.approx(s)
    assert arc.project(arc.points[-1],0.) == pytest.approx(.18)


def tracker(part):
    return FastTracker(FastLeg('test', part.points[0], part.points[-1], (part,)),None)


@pytest.mark.parametrize('sign', [1,-1])
def test_delayed_tangent_does_not_duplicate_lateral_feedforward(monkeypatch,sign):
    arc = fillet(sign)
    drive = tracker(arc)
    s = .16
    drive.elapsed = arc.time_at(s)
    actual = arc.point_at(s)
    future = arc.point_at(s+.12*route.DELAYS[0])
    yaw = arc.point_at(s+.12*route.DELAYS[2]).yaw
    monkeypatch.setattr(route,'predict',lambda *args:future._replace(yaw=yaw))
    velocity = (.12,0.,sign*.5)
    sample = SimpleNamespace(pose=actual,velocity=velocity,stamp=1.)
    vx,vy,w = drive.command(sample,[(1.,velocity)])
    assert drive.metrics['predicted_heading_error_rad']==pytest.approx(0.,abs=1e-8)
    assert w == pytest.approx(sign*.5)
    assert math.hypot(vx,vy)==pytest.approx(.12)
    assert vy == pytest.approx(.12*math.sin(future.yaw-yaw))


def test_preemptive_command_keeps_yaw_and_fails_closed(monkeypatch):
    drive = tracker(fillet())
    command = (.12, .04, .5)
    monkeypatch.setattr(route,'stopping_clearance',lambda field,pose,v:.04-.5*abs(v[1]))
    proposed, limited = drive._bend_command(None, command)
    assert limited and proposed == pytest.approx((.12,.02,.5))
    monkeypatch.setattr(route,'stopping_clearance',lambda *args:.019)
    # Leave the unsafe command visible to the independent MissionDrive guard.
    assert drive._bend_command(None,command)==(command,False)


def test_known_command_lag_is_not_slip():
    drive = tracker(fillet())
    history = [(i*.05, (.12,i*.001,.5)) for i in range(21)]
    assert drive._arc_slip(1.,.016,history,.02)==0.
    assert 0. < drive._arc_slip(1.,.08,history,.02) <= .05


@pytest.mark.parametrize('sign', [1,-1])
def test_steering_that_cancels_a_slide_does_not_erase_the_disturbance(sign):
    drive = tracker(fillet())
    drive.arc_drift = sign*.015
    drive.side = -sign*.004
    history = [(.75, (.12,0.,.5)), (.8, (.12,-sign*.03,.5))]
    estimate = drive._arc_slip(1.,0.,history,.02)
    assert estimate == pytest.approx(sign*.015)
    drive.side = sign*.001
    drive._arc_slip(1.02,0.,history,.02)
    assert abs(drive.arc_drift) < .015


@pytest.mark.parametrize('sign', [1,-1])
@pytest.mark.parametrize('initial,recent,limit', [
    (.12,'opposite',.037),(.04,'quiet',.037),(.04,'opposite',.024),(.04,'same',.032)])
def test_prior_straight_damping_preserves_steering_for_confirmed_slip(monkeypatch, sign, initial, recent, limit):
    arc = fillet()
    arc = motion('arc',arc.points,.12,.13,initial,.09)
    drive = tracker(arc)
    drive.high_response = True
    drive.arc_drift = sign*.024
    drive.last = .98
    pose = arc.point_at(.12)
    drive.elapsed = arc.time_at(.12)
    monkeypatch.setattr(route,'predict',lambda *args:pose)
    monkeypatch.setattr(route,'stopping_clearance',lambda *args:.05)
    sample = SimpleNamespace(pose=pose,velocity=(.12,sign*.03,.5),stamp=1.)
    history = [(t,(.12,0.,.5)) for t in (.75,.80,.85,1.)]
    # A strong steering pulse still in the queue must not prompt a second
    # full-amplitude command in the opposite direction.
    if recent == 'opposite':
        history.insert(-1, (.91,(.12,sign*.032,.5)))
    if recent == 'same':
        history.insert(0, (.68,(.12,-sign*.032,.5)))
    _,vy,_ = drive.command(sample,history)
    assert -sign*vy == pytest.approx(limit)


@pytest.mark.parametrize('sign', [1,-1])
def test_slip_lead_requires_growing_residual_and_excludes_steering(sign):
    drive = tracker(fillet())
    quiet = [(t,(.04,0.,.17)) for t in (.75,.80,.85)]
    first = drive._arc_slip(1.,sign*.003,quiet,.02)
    assert first == pytest.approx(sign*.0034)
    growing = drive._arc_slip(1.02,sign*.009,quiet,.02)
    assert sign*growing > .020
    commanded = [(t,(.04,sign*.02,.17)) for t in (.80,.85,.90)]
    assert abs(drive._arc_slip(1.05,sign*.02,commanded,.03)) < abs(growing)
    assert tracker(fillet())._arc_slip(1.05,sign*.02,commanded,.03) == 0.


@pytest.mark.parametrize('sign', [1,-1])
def test_arc_correction_keeps_direction_only_until_pending_motion_can_center(sign):
    drive = tracker(fillet(sign))
    drive.side = .005*sign
    reverse = -.010*sign
    assert drive._arc_correction(reverse, 0.) == reverse
    drive.arc_drift = -.020*sign
    assert drive._arc_correction(reverse, .005*sign)*sign > 0.
    assert drive._arc_correction(reverse, .030*sign) == reverse
    assert drive._arc_correction(.12*sign, 0.) == .046*sign
    drive.arc_drift = .020*sign
    assert drive._arc_correction(reverse, 0.) == reverse


@pytest.mark.parametrize('sign', [1,-1])
def test_entry_and_slip_limit_tangent_and_yaw_together(sign,monkeypatch):
    part = motion('arc',fillet(sign).points,.12,.13,.04,.09)
    drive = tracker(part)
    monkeypatch.setattr(route,'predict',lambda pose,*_: pose)
    monkeypatch.setattr(route,'stopping_clearance',lambda *args:.050)
    for i in range(6):
        s = i*.0008
        pose = part.point_at(s)
        read = SimpleNamespace(pose=pose,stamp=1.+i*.02,velocity=(.04,0.,sign*.04/.24))
        vx,vy,w = drive.command(read,[(read.stamp,(.04,0.,sign*.04/.24))])
        assert vx == pytest.approx(.04,abs=1e-4)
        assert abs(w) < .20
        assert drive.arc_cap == pytest.approx(.04)
    # Releasing must use the curve's own acceleration, never jump to cruise.
    drive.elapsed = part.time_at(.05)
    read.pose = part.point_at(.05)
    read.stamp += .02
    drive.command(read,[(read.stamp,ZERO)])
    assert drive.arc_cap == pytest.approx(.04+.02*part.acceleration)
    drive.arc_cap = .12
    read.stamp += .02
    read.velocity = (.12,sign*.033,sign*.5)
    drive.command(read,[(read.stamp-.05*i,ZERO) for i in range(6,-1,-1)])
    assert .04 < drive.arc_cap < .12
    assert drive.arc_y*sign < 0.


@pytest.mark.parametrize('sign', [1, -1])
def test_turn_ratio_estimator_rejects_ramps_and_respects_delay_interval(sign):
    drive = tracker(fillet(sign))
    k = sign/.24
    vel = (.12,0.,.54*sign)
    stamps = (.76,.81,.86)
    ramp = [(t,(v,0.,k*v)) for t,v in zip(stamps,(.08,.10,.12))]
    assert drive._arc_bias(1.,vel,ramp,.02,k)==0.
    plateau = [(t,(.12,0.,.5*sign)) for t in stamps]
    for _ in range(20):
        gain = drive._arc_bias(1.,vel,plateau,.02,k)
    assert gain==pytest.approx(.08,abs=.0001)
    changing = [(t,(.12,0.,w*sign)) for t,w in zip(stamps,(.49,.51,.53))]
    assert drive._arc_bias(1.,vel,changing,.02,k)==pytest.approx(gain)
    assert drive._arc_bias(1.,ZERO,plateau,.02,k)==pytest.approx(gain)


def test_exit_measurement_stays_on_arc_when_command_is_straight(monkeypatch):
    arc = fillet()
    end = arc.points[-1]
    goal = end._replace(y=end.y+.6)
    straight = motion('line',(end,goal), .60,1.15,initial=.09)
    field = SimpleNamespace(permits=lambda *args:True)
    drive = FastTracker(FastLeg('test',arc.points[0],goal,(arc,straight)),field)
    drive.elapsed = arc.duration + 1e-7
    actual = arc.point_at(arc.length-.016)
    monkeypatch.setattr(route,'predict',lambda *args:end)
    sample = SimpleNamespace(pose=actual,velocity=(.09,0.,.3),stamp=1.)
    drive.command(sample,[(1.,ZERO)])
    assert drive.metrics['cte_mm']==pytest.approx(0.,abs=1e-8)
    assert drive.metrics['heading_error_rad']==pytest.approx(0.,abs=1e-8)
    assert drive.metrics['exit_along_m']<0.
    assert drive.waiting and drive.arc_guard


@pytest.mark.parametrize('sign', [1, -1])
@pytest.mark.parametrize('bias,limit', [(0.,.032),(.08,.028),(-.08,.028)])
def test_long_station_turn_reserves_lateral_braking_headroom(sign,bias,limit):
    turn = motion('turn', (Pose(0.,0.,0.), Pose(.068,0.,sign*math.pi/2)), 1.68,3.8)
    drive = tracker(turn)
    drive.turn_bias = bias
    drive.elapsed = .70*turn.duration
    read = SimpleNamespace(pose=turn.sample(drive.elapsed),velocity=ZERO,stamp=1.)
    _,vy,w = drive.command(read, [(1.,ZERO)])
    assert vy == pytest.approx(-sign*limit)
    assert sign*w > 0.
