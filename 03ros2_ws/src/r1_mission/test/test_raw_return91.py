"""Real raster and delayed four-wheel/OPS loop, including the RAW departure boundary."""
import math
from types import SimpleNamespace as NS

import pytest

from r1_mission.drive_plan import distance, SWEEP_MARGIN, Pose
from r1_mission.station_nudge import MotionError
from test_turntable_clearance import raw_rig


def parked(path, dx, dy, stage="RAW_PICK_1", gain=1.45, phase=.035, delay=.20):
    r = raw_rig(path, stage, gain=gain, phase=phase, delay=delay)
    r.true = Pose(r.nominal.x+dx*.001, r.nominal.y+dy*.001, r.nominal.yaw)
    r.readings.clear()
    r.trajectory.clear()
    r.min_true_clearance = math.inf
    r.next_ops = r.time
    r.update_odom()
    r.setup()
    r.move_to_turntable_view()
    return r


@pytest.mark.parametrize("stage", ["RAW_PICK_1", "RAW_PICK_2"])
@pytest.mark.parametrize("dx,dy", [(-51.,138.4), (-51.,144.), (-59.,0.), (-59.,138.4),
                                   (-59.,144.), (0.,144.), (0.,-144.), (-59.,-144.),
                                   (-70.,155.), (-70.,-155.), (20.,-139.), (60.,148.)])
def test_departure_recovers_inward_with_wheel_plant(tmp_path, stage, dx, dy):
    r = parked(tmp_path, dx, dy, stage)
    targets = []
    move = r.drive.move

    def checked(target, **kw):
        start = r.read().pose
        assert r.session._recentering and kw["exact"]
        assert abs(target.y-r.nominal.y) <= .13800001
        assert abs(target.x-r.nominal.x) <= abs(start.x-r.nominal.x)+1e-9
        assert abs(target.y-r.nominal.y) <= abs(start.y-r.nominal.y)+1e-9
        assert r.field.permits(start, target, SWEEP_MARGIN)
        targets.append(target)
        return move(target, **kw)

    r.drive.move = checked
    r.session.travel()
    assert targets and targets[-1] == r.nominal
    if abs(dy) > 138.:
        assert targets[0].y == r.nominal.y
    assert distance(r.read().pose, r.nominal) < .008
    assert r.min_true_clearance >= SWEEP_MARGIN and r.drive.minimum_clearance >= SWEEP_MARGIN
    assert not r.corrector.history and not any(r.vel_out) and not any(r.motor.sent)
    assert not r.session._recentering and r.session._lock is None and math.isinf(r.drive.deadline)


@pytest.mark.parametrize("dx,dy", [(-59., 0.), (0.,144.), (0.,-144.), (-55.01,140.), (0.,140.01), (125.01,0.)])
def test_alignment_never_receives_drift_margin(tmp_path, dx, dy):
    r = parked(tmp_path, dx, dy)
    with pytest.raises(MotionError, match="原料区微动超过"):
        r.session._limit(r.true)
    assert not r.motion_log and not r.session._recentering


@pytest.mark.parametrize("dx,dy", [(-70.1,0.), (0.,155.1), (0.,-155.1), (125.1,0.)])
def test_departure_outside_cap_stops_before_motion(tmp_path, dx, dy):
    r = parked(tmp_path, dx, dy)
    with pytest.raises(MotionError, match="离站超过"):
        r.session.travel()
    assert not r.session._recentering and not r.motion_log and not any(r.vel_out)
    assert r.session._lock is None and math.isinf(r.drive.deadline)


@pytest.mark.parametrize("dx,dy", [(-60.,140.), (-57.,145.), (-59.,144.), (-58.,144.)])
def test_outward_or_retaining_overflow_not_allowed(tmp_path, dx, dy):
    r = parked(tmp_path,-59.,144.)
    r.session._recentering = True
    r.drive._last = r.read()
    with pytest.raises(MotionError, match="只允许"):
        r.session._limit(Pose(r.nominal.x+dx*.001, r.nominal.y+dy*.001, r.nominal.yaw))
    assert not r.motion_log


@pytest.mark.parametrize("fault", ["permits", "obstacle", "stop", "arm", "exception"])
def test_failure_restores_envelope_no_unchecked_motion(tmp_path, fault, monkeypatch):
    r = parked(tmp_path,-59.,144.)
    if fault == "permits":
        monkeypatch.setattr(r.field.__class__, "permits", lambda *args: False)
    if fault == "obstacle":
        r.field.boxes.append((r.true.x, r.true.y, .012, .012))
    if fault == "stop":
        r.block = "STOP"
    if fault == "arm":
        original = r.axis_feedback
        def faulted():
            axes = original()
            axes["2"]["fault"] = 1
            return axes
        r.session._position = faulted
    if fault == "exception":
        def broken(_):
            assert r.session._recentering
            raise MotionError("recenter failed")
        r.session.align.recenter = broken
    with pytest.raises((MotionError, RuntimeError)):
        r.session.travel()
    assert not r.session._recentering and not r.motion_log and not any(r.vel_out)
    assert r.session._lock is None and math.isinf(r.drive.deadline)
    with pytest.raises(MotionError, match="原料区微动超过"):
        r.session._limit(r.true)

@pytest.mark.parametrize("stage", ["RAW_PICK_1", "RAW_PICK_2"])
@pytest.mark.parametrize("drift", [(0.,2.), (-5., 4.8), (-8.,5.6)])
def test_seventy_five_second_hold_only_ops_drifts(tmp_path, stage, drift):
    """Separate encoder drift from actual vehicle movement at the target station."""
    r = parked(tmp_path,-51.,138.4,stage)
    r.session._lock_view(r.session.view)
    spot = r.drive.wait()
    assert abs(spot.y-r.nominal.y-.1384) < .0001
    before = r.true
    for i in range(1,76):
        r.drift = drift[0]*i/75.,drift[1]*i/75.,0.
        r.advance(1.)
    assert not r.motion_log and distance(before,r.true) < 1e-8
    observed = r.read().pose
    assert observed.x == pytest.approx(spot.x+drift[0]/1000., abs=.0001)
    assert observed.y == pytest.approx(spot.y+drift[1]/1000., abs=.0001)
    with pytest.raises(MotionError, match="原料区微动超过"):
        r.session._limit(observed)
    r.session.travel()
    assert r.motion_log and not r.session._recentering and not r.corrector.history
    assert distance(r.read().pose,r.nominal) < .008
    assert distance(r.true,r.nominal) < .015  # uncompensated physical residual includes the bias
    assert min(r.min_true_clearance, r.drive.minimum_clearance) >= SWEEP_MARGIN
    assert not any(r.vel_out) and not any(r.motor.sent)
