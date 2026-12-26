"""Micro calibration with delayed motors and an independently scheduled OPS clock."""
from dataclasses import replace
import math

import pytest

from r1_mission.station_calibration import CalibrationError, mapping_from
from r1_mission.station_nudge import MotionError, body_target, displacement
from test_station_closed_loop import Rig


class BreakawayRig(Rig):
    """Stress fixture, not a fitted vehicle model. Gains act on delayed commands."""
    def __init__(self, tmp, release_mm, after_gain, reverse_gain=.45, direction=1):
        self.release_mm = release_mm
        self.after_gain = after_gain
        self.reverse_gain = reverse_gain
        self.direction = direction
        self.reversals = 0
        super().__init__(tmp)

    def advance(self, dt):
        x = displacement(self.nominal, self.true)[0]*self.direction
        # High static resistance followed by a slip. A reversal needs
        # further pulses. No position or deadline is injected into the loop.
        if self.commands and self.commands[0][1][0]*self.direction < 0:
            gain = self.reverse_gain
        else:
            gain = .18 if x < self.release_mm else self.after_gain
        self.gain = (gain, 1., 1.)
        super().advance(dt)

    def command(self, item, values):
        if values[0]*self.direction < 0 <= self.vel_out[0]*self.direction:
            self.reversals += 1
        super().command(item, values)


def step(r, dx=30., angle=0.):
    r.drive.wait()
    start = r.time
    target = body_target(r.true, dx, yaw_deg=angle)
    end = r.drive.move(target, speed=.07, exact=True)
    error = displacement(end, target)
    return r.time-start, math.hypot(*error[:2]), abs(error[2])


@pytest.mark.parametrize("release,after", [(21., 1.30), (23., 1.38), (20., 1.415), (21., 1.45)])
@pytest.mark.parametrize("sign", [-1, 1])
def test_delayed_breakaway_recovers(tmp_path, release, after, sign):
    r = BreakawayRig(tmp_path, release, after, direction=sign)
    r.drive.precision_finish = True  # Bound optical tolerance < 2 mm
    elapsed, error, dyaw = step(r, sign*30.)
    peak = max(displacement(r.nominal, p)[0]*sign for p in r.trajectory)
    print("breakaway", sign, release, "peak", round(peak, 3), "pulse groups", r.reversals,
          "elapsed", round(elapsed, 3), "error mm", round(error, 4))
    if after < 1.40:
        # The original two fixtures now overshoot by only 1.02 / 1.25 mm.
        assert 30. < peak <= 31.30
        assert elapsed <= 3.8 and 1 <= r.reversals <= 2
    else:
        # Reproduce the full 2 mm breakaway with the softer ramp too.
        assert 31.95 <= peak <= 32.10
        assert 3. <= elapsed <= 3.8 and 2 <= r.reversals <= 3
    assert error <= .65 and dyaw <= .15 and not any(r.vel_out)
    assert r.drive.settled(r.read())


@pytest.mark.parametrize("dx,angle,cap", [(30., 0., None), (0., 4., None), (30., 0., .65)])
def test_stuck_timeout_and_stop(tmp_path, dx, angle, cap):
    r = Rig(tmp_path, gain=(0., 0., 0.))
    r.drive.wait()
    t = r.time
    if cap:
        r.drive.deadline = t+cap
    budget = cap or (6.5+abs(dx)/55.+abs(math.radians(angle))/.12)
    with pytest.raises(MotionError, match="低速 OPS 点到点未到达") as e:
        step(r, dx, angle)
    msg = str(e.value)
    print(msg)
    for term in (f"dx={dx:+.3f} mm", "dy=", f"dyaw={angle:+.3f} deg",
                 f"elapsed={budget:.3f} s", "settled=False"):
        assert term in msg
    assert r.time-t == pytest.approx(budget, abs=1e-7)
    assert not any(r.vel_out) and not any(r.commands[-1][1])


def delay_one_exposure(r, gap):
    drive = r.drive
    send = drive._command
    decisions, paused, neutral = [], [], []
    def capture(item, values):
        decisions.append((r.time, item.stamp, values))
        send(item, values)
        if not paused and r.time-decisions[0][0] >= .19 and values[0] > 0:
            paused.append((r.time, item.stamp))
            r.next_ops = item.stamp+gap

    def stop():
        neutral.append(r.time)
        r.zero()

    drive._command = capture
    drive.stop = stop
    return decisions, paused, neutral


@pytest.mark.parametrize("gap", [.0512, .055, .075, .095, .145, .150])
def test_pause_ops_not_the_scheduler(tmp_path, gap):
    r = Rig(tmp_path)
    decisions, paused, neutral = delay_one_exposure(r, gap)
    _, err, angle = step(r)
    t, stamp = paused[0]
    print("gap ms", 1000*gap, "error mm", round(err, 4))
    assert err <= .65 and angle <= .15
    assert all(a[1] < b[1] for a, b in zip(decisions, decisions[1:]))
    assert not [d for d in decisions if t < d[0] < stamp+gap-1e-8]
    assert any(d[0] >= stamp+gap-1e-8 for d in decisions)
    # Explicitly expire the old nonzero pulse once. The smoother otherwise
    # holds its last input for 250 ms, even with no further publications.
    assert neutral[0]-t == pytest.approx(.05, abs=1e-7)
    assert len(neutral) == 2 and not any(r.vel_out)


def test_true_ops_loss_has_own_watchdog(tmp_path):
    r = Rig(tmp_path)
    sent, paused, neutral = delay_one_exposure(r, math.inf)
    with pytest.raises(MotionError, match=r"缺少新 OPS 采样 .*age=.* ms, .*since_new=.* ms") as e:
        step(r)
    print(e.value)
    assert .28 < r.time-paused[0][1] <= .291
    assert sent[-1][0] == paused[0][0] and neutral[-1] == r.time
    assert not any(r.vel_out) and not any(r.commands[-1][1])


def test_scheduler_late_with_fresh_ops(tmp_path):
    r = Rig(tmp_path)
    r.drive.wait()
    t = r.time
    def late(dt):
        r.advance(.225 if r.time-t >= .19 else dt)
    r.drive.sleep = late
    with pytest.raises(MotionError, match="工位控制调度中断"):
        step(r)
    assert r.time-r.read().stamp < .021 and not any(r.vel_out)


def test_abort_wins_while_polling(tmp_path):
    r = Rig(tmp_path)
    _, paused, _ = delay_one_exposure(r, .14)
    def abort(dt):
        r.advance(dt)
        if paused and r.time-paused[0][0] >= .075:
            r.block = "operator stop"
    r.drive.sleep = abort
    with pytest.raises(MotionError, match="operator stop"):
        step(r)
    assert r.time-paused[0][0] <= .09 and not any(r.vel_out)


def micro_with_pixel_gap(r, gap_px, capture_index):
    s = r.session
    acquire = s._capture
    ref = mapping_from(r.store.read(r.layer), r.layer, s.view, reference_only=True)
    reference = (ref.ref,) if r.layer == "turntable" else ref.centres
    calls = []
    def capture():
        frame = acquire()
        calls.append(frame)
        if len(calls) == capture_index:
            points = list(reference)
            x, y = points[-1]
            points[-1] = (x+gap_px, y)  # Eg. last ring differs, centre still perfect.
            return replace(frame, points=tuple(points))
        return frame
    s._capture = capture
    s.calibrate("micro")
    return calls


@pytest.mark.parametrize("stage", ["ROUGH_1", "STORAGE_2", "RAW_PICK_1"])
@pytest.mark.parametrize("gap", [4.50, 4.82, 5.50, 6., 6.5])
def test_post_move_recheck_including_last_yaw(tmp_path, stage, gap):
    r = Rig(tmp_path, stage)
    n = 5 if r.layer == "turntable" else 7
    frames = micro_with_pixel_gap(r, gap, n)
    assert len(frames) == n
    assert r.store.read(r.layer)["micro_calibration"]["complete"]
    assert not any(r.vel_out) and not r.corrector.history


@pytest.mark.parametrize("stage,index,gap,threshold", [
    ("ROUGH_1", 1, 8.01, 8.), ("RAW_PICK_1", 1, 10.01, 10.),
    ("ROUGH_1", 3, 14.01, 14.), ("STORAGE_2", 5, 14.01, 14.),
    ("ROUGH_1", 7, 14.01, 14.), ("RAW_PICK_1", 5, 18.01, 18.),
])
def test_bad_origin_never_commits(tmp_path, stage, index, gap, threshold):
    r = Rig(tmp_path, stage)
    path = r.store.paths[r.layer]
    old = path.read_bytes()
    with pytest.raises(CalibrationError) as e:
        micro_with_pixel_gap(r, gap, index)
    print(stage, index, e.value)
    assert f"max={gap:.2f} px > {threshold:.1f} px" in str(e.value)
    assert path.read_bytes() == old and not any(r.vel_out)
    assert bool(r.session.align.moves) == (index != 1)


def test_exact_four_pixels_permitted_at_start(tmp_path):
    r = Rig(tmp_path)
    # Stop after a successful origin check, before any calibration motion.
    class Started(Exception):
        pass
    def enabled():
        raise Started
    r.session.enable = enabled
    with pytest.raises(Started):
        micro_with_pixel_gap(r, 4., 1)
    assert not any(r.vel_out)


@pytest.mark.parametrize("cap", [None, 8.])
def test_micro_budget_includes_entry_without_overriding_earlier_deadline(tmp_path, cap):
    r = Rig(tmp_path)
    t = r.time
    if cap:
        r.drive.deadline = t+cap
    observed = []
    def budget(start):
        observed.append(r.drive.deadline-t)
    r.session._micro = budget
    r.session.calibrate("micro")
    assert observed == [cap or 95.]


@pytest.mark.parametrize("px,ok", [(5.50, True), (6.51, True), (14.01, False)])
def test_all_eight_steps_on_actual_rough_map(tmp_path, px, ok):
    from r1_mission import field_layout as fl
    layout = fl.default_layout()
    r = Rig(tmp_path)
    # Recreate the original tight calibration geometry with a real obstacle.
    layout["obstacles"]=[dict(id="fixture",shape="rect",x_mm=125,y_mm=1200,width_mm=50,height_mm=580)]
    r.field = fl.dynamic_field(layout)
    r.nominal = r.true = r.target = fl.locations(layout)["ROUGH"]
    r.readings.clear()
    r.update_odom()
    r.setup()
    saved = r.store.paths[r.layer]
    previous = saved.read_bytes()
    if ok:
        micro_with_pixel_gap(r, px, 7)
        assert r.store.read(r.layer)["micro_calibration"]["complete"]
    else:
        with pytest.raises(CalibrationError, match="max=14.01 px > 14.0 px"):
            micro_with_pixel_gap(r, px, 7)
        assert saved.read_bytes() == previous
    moves = [x for x in r.trace if x["type"] == "move"]
    assert [x["action"] for x in moves] == [
        "微动 X", "OPS 回原位", "微动 Y", "OPS 回原位",
        "标定转向过渡", "标定转向过渡", "微动 Yaw", "OPS 回原位"]
    for move in moves:
        dx, dy, da = [a-b for a, b in zip(move["actual"], move["requested"])]
        assert math.hypot(dx, dy) <= 2.5 and abs(da) <= .50
        assert move["min_clearance_mm"] >= 4.
    print("eight steps", px, "saved", ok, "elapsed", round(r.time-1., 3),
          "minimum clearance", moves[-1]["min_clearance_mm"])
    assert not any(r.vel_out)


def test_age_guard_includes_new_sample_age(tmp_path):
    r = Rig(tmp_path)
    r.drive.wait()
    r.next_ops = math.inf
    r.advance(.310)
    with pytest.raises(MotionError, match=r"缺少新 OPS 采样 .*age=310.0 ms, .*since_new=310.0 ms"):
        r.drive.sample()
