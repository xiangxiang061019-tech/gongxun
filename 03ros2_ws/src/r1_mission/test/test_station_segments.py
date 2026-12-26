"""Station entry, departure and camera handoff with ROS-free controller inputs."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from r1_mission.drive_plan import Field, Pose, distance, in_body, wrap
from r1_mission.fast_route import FastLeg, FastTracker, motion, plan_fast
from r1_mission.mission_definition import load_mission_definition
from r1_mission.ops_calibration import OpsDriftCorrector

ZERO = (0., 0., 0.)


def reading(pose, stamp, speed=ZERO):
    return SimpleNamespace(pose=pose, velocity=speed, stamp=stamp)


@pytest.mark.parametrize("zone", (1, 2))
@pytest.mark.parametrize("f429", (False, True))
def test_turn_only_at_gate_and_leave_with_heading_held(zone, f429):
    root = Path(__file__).resolve().parents[1]
    m = load_mission_definition(root / 'config/mission.yaml')
    field = Field([0]*240*240, 240, 240, .01, Pose(0.,0.,0.), (.145,.14))
    field.boxes = [(x,y,.225,.225) for x in (.775,1.625) for y in (.775,1.625)]
    field.boxes += [(.05,1.2,.05,.29), (1.2,2.35,.29,.05)]
    def pose(cp):
        return Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
    start = pose(m.start_zones[zone])
    count = 0
    for cp in m.checkpoint_sequence(zone):
        end = pose(cp)
        leg = plan_fast(m.corridors, field, start, end, cp.stage, f429=f429)
        if f429:
            assert leg.parts[0].initial == leg.parts[-1].final == 0.
            assert all(a.final == b.initial for a,b in zip(leg.parts,leg.parts[1:]))
            assert not any(part.kind == 'arc' for part in leg.parts)
            for p in leg.parts:
                a,b = p.points[0],p.points[-1]
                if p.kind == 'turn':
                    assert a[:2] == b[:2] and field.permits(a,b,.025)
                    assert abs(wrap(b.yaw-a.yaw)) == pytest.approx(math.pi/2)
                    assert p.peak <= 3.18 and p.acceleration == pytest.approx(5.95)
                else:
                    assert abs(wrap(b.yaw-a.yaw)) < 1e-6
        for new in leg.parts:
            if new.kind == 'turn' and abs(wrap(new.points[1].yaw-new.points[0].yaw)) > 3.0:
                assert not f429 and new.peak == pytest.approx(1.20)
            if new.kind == 'arc':
                assert not f429 and new.peak <= .168
            if new.kind == 'slide':
                assert new.initial == new.final == 0.
                assert new.peak == pytest.approx((.106 if cp.stage=="RETURN_TO_START" else .20) if f429 else .055)
        for i, part in enumerate(leg.parts):
            if part.kind != 'slide' or part.initial or part.final:
                continue
            count += 1
            a,b = part.points
            forward,left = in_body(b.x-a.x, b.y-a.y, a.yaw)
            assert forward == pytest.approx(0.)
            if f429:
                assert abs(left) == pytest.approx(.090)
                assert cp.stage in ("QR_SCAN", "RETURN_TO_START")
                assert leg.parts[i+1 if cp.stage=="QR_SCAN" else i-1].kind=="turn"
                continue
            assert abs(left) == pytest.approx(.068)
            assert a.yaw == b.yaw
            assert i in (0, len(leg.parts)-1)
            turn = leg.parts[1 if i == 0 else i-1]
            assert turn.kind == 'turn' and distance(*turn.points) == 0.
            assert turn.points[0][:2] == (b if i == 0 else a)[:2]
            assert abs(wrap(turn.points[-1].yaw-turn.points[0].yaw)) == pytest.approx(math.pi/2)
        start = end
    assert count == (0 if f429 else 8)


@pytest.mark.parametrize("sign", (1, -1))
def test_slide_waits_for_yaw_and_rejects_repeated_settle_stamps(sign):
    a, b, c = Pose(0.,0.,-math.pi/2), Pose(0.,0.,0.), Pose(0.,sign*.068,0.)
    pivot = motion('turn',(a,b),2.4,3.8)
    slide = motion('slide',(b,c),.055,.32)
    tracker = FastTracker(FastLeg('rough',a,c,(pivot,slide)),None)
    tracker.elapsed = pivot.duration + 1e-7
    def move(p,t,v=ZERO):
        return tracker.command(reading(p,t,v),[(t,ZERO)])
    for i in range(6):
        assert move(b,1.+i*.02,(0.,0.,.1))[1] == 0.
    for i in range(6):
        cmd = move(b,1.12+i*.02)
    assert sign*cmd[1] > 0.
    for _ in range(20):
        assert move(c,1.24) == ZERO
    assert tracker.elapsed < tracker.leg.duration
    for i in range(7):
        move(c,1.26+i*.02)
    assert tracker.elapsed == tracker.leg.duration


def test_slide_brakes_before_reversal_and_cross_track_stop(monkeypatch):
    a,b = Pose(0.,0.,0.), Pose(0.,.068,0.)
    tracker = FastTracker(FastLeg('slide',a,b,(motion('slide',(a,b),.055,.32),)),None)
    monkeypatch.setattr('r1_mission.fast_route.predict',lambda *args: Pose(0.,.070,0.))
    assert tracker.command(reading(Pose(0.,.063,0.),1.),[(1.,ZERO)]) == ZERO
    with pytest.raises(ValueError,match='lost path'):
        tracker.command(reading(Pose(.025,.063,0.),1.02),[(1.02,ZERO)])


def test_slide_trims_short_stop_and_resets_dwell_after_sample_gap():
    a,b = Pose(0.,0.,0.), Pose(0.,.068,0.)
    tracker = FastTracker(FastLeg('slide',a,b,(motion('slide',(a,b),.055,.32),)),None)
    def move(t, y=.067):
        return tracker.command(reading(Pose(0.,y,0.),t),[(t,ZERO)])
    assert move(1.,.065)[1] > 0.
    assert move(1.02) == ZERO
    assert move(1.06) == ZERO
    assert move(1.15) == ZERO
    assert tracker.elapsed < tracker.leg.duration
    for i in range(1, 7):
        assert move(1.15+i*.02) == ZERO
    assert tracker.elapsed == tracker.leg.duration


def test_visual_anchor_uses_stationary_median_and_wrapped_angles():
    corr = OpsDriftCorrector()
    target = Pose(1.2,2.05,math.pi)
    obs = [reading(Pose(1.19,2.04,math.pi+(-1)**i*.001),1.+.02*i) for i in range(7)]
    obs[-1].pose = Pose(1.1915,2.04,-math.pi+.001)
    res = corr.update_from_window('STORAGE_2',target,obs,aligned=True,now_mono=1.13)
    assert res.accepted and res.dx_mm == pytest.approx(10.)
    assert abs(res.dyaw_deg) < .1
    before = corr.transform
    obs[2].velocity = (.1,0.,0.)
    for stage, samples, aligned in [
        ('STORAGE_2',obs,True),('STORAGE_2',obs[-1:]*8,True),
        ('STORAGE_2',obs,False),('RAW_PICK_1',obs,True)
    ]:
        assert not corr.update_from_window(stage,target,samples,aligned=aligned,now_mono=1.13).accepted
        assert corr.transform == before
