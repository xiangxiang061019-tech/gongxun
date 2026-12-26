"""Exercise the live axis fields during motion, rest and camera polling."""
import math
from types import SimpleNamespace as NS

import pytest

from r1_mission.station_nudge import MotionError, body_target, displacement
from r1_mission.workcell_config import arm_positions
from test_station_closed_loop import Rig


def arm_trace(rig, mutate):
    def read():
        frames = rig.axis_feedback()
        mutate(frames)
        return frames
    rig.session._position = read


def enter(rig):
    rig.session._enter(calibration=True)
    return rig.time


@pytest.mark.parametrize("angle", [.8, 1.5, 2.0, -1.5])
def test_lateral_reaction(tmp_path, angle):
    r = Rig(tmp_path)
    start = enter(r)
    def pulse(axes):
        if .08 < r.time-start < .28:
            axis = axes["2"]
            axis.update(pos=axis["target"]+angle, moving=True, state_name="MOVING")
    arm_trace(r, pulse)
    trace = []
    def send(item, values):
        trace.append(values)
        r.command(item, values)
    r.drive._command = send
    target = body_target(r.true, left_mm=30.)
    pos = r.drive.move(target, speed=.07, exact=True)
    error = displacement(pos, target)
    assert math.hypot(*error[:2]) <= .65 and abs(error[2]) <= .15
    assert not any(r.vel_out)
    assert 0. < max(abs(v[1]) for v in trace) <= .055
    r.session._verified()


@pytest.mark.parametrize("change,why", [
    (dict(pos=-87.99), "偏离"),
    (dict(target=-89.99), "目标改变"),
    (dict(target=None), "目标无效"),
    (dict(target=math.nan), "目标无效"),
    (dict(moving=True), "回拉超过"),
    (dict(fault=0x8F), "fault"),
    (dict(homed=False), "未回零"),
    (dict(bus_faulted=True), "bus_faulted"),
    (dict(motion_blocked=True), "motion_blocked"),
    (dict(motor_ok=False), "motor_ok=False"),
    (dict(rx_mono=0.), "反馈过期"),
    (dict(state_name="OFFLINE"), "OFFLINE"),
    (dict(state_name="HOMING"), "HOMING"),
    (dict(state_name="FAULT"), "FAULT"),
    (dict(state_name="JOG"), "JOG"),
])
def test_fault_during_move_stops_now(tmp_path, change, why):
    r = Rig(tmp_path)
    start = enter(r)
    def fault(axes):
        if r.time-start >= .08:
            axes["2"].update(change)
    arm_trace(r, fault)
    with pytest.raises(MotionError, match=why) as e:
        r.drive.move(body_target(r.true, left_mm=30.), speed=.07, exact=True)
    assert all(x in str(e.value) for x in ("R 轴", "live=", "target=", "lock=", "state=", "moving=", "fault="))
    assert not any(r.vel_out) and not any(r.commands[-1][1])
    assert r.time-start <= (.71 if change.get("moving") else .091)
    assert not r.corrector.history


def test_multi_axis_pull_denied(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    def shake(axes):
        if r.time-start >= .08:
            axes["2"]["moving"] = axes["1"]["moving"] = True
    arm_trace(r, shake)
    with pytest.raises(MotionError, match="多轴回拉.*X 轴.*R 轴"):
        r.drive.move(body_target(r.true, left_mm=30.), exact=True)
    assert not any(r.vel_out)


def test_wall_limit_reserves_extra_x(tmp_path):
    r = Rig(tmp_path, "RAW_PICK_1")
    s = r.session
    s._lock = s.view
    r.drive.field = NS(radius=.20, x0=0., y0=0., x1=r.nominal.x+.20+.05973+.005, y1=2.4)
    with pytest.raises(MotionError, match="外墙"):
        s._limit(r.nominal)
    r.drive.field.x1 += .002
    s._limit(r.nominal)


@pytest.mark.parametrize("axis,pos", [("0", 130.81), ("1", -1.3), ("2", -89.49)])
def test_entry_recovers_or_times_out(tmp_path, axis, pos):
    r = Rig(tmp_path)
    start = r.time
    def pull(axes):
        if r.time-start < .52:
            axes[axis].update(pos=pos, moving=True)
    arm_trace(r, pull)
    enter(r)
    assert .52 <= r.time-start < .71 and not any(r.vel_out)
    arm_trace(r, lambda axes: axes[axis].update(pos=pos))
    start = r.time
    with pytest.raises(MotionError, match=r"轴.*live=.*tol=.*1.20 s") as exc:
        r.session._verified()
    assert "ZXR"[int(axis)]+" 轴" in str(exc.value)
    assert 1.19 < r.time-start < 1.22


def test_hard_fault_on_second_axis_beats_first_pending(tmp_path):
    r = Rig(tmp_path)
    enter(r)
    def fault(axes):
        axes["0"].update(moving=True)
        axes["1"].update(homed=False)
    arm_trace(r, fault)
    with pytest.raises(MotionError, match="X 轴未回零"):
        r.session._verified()
    with pytest.raises(RuntimeError, match="X 轴未回零.*target="):
        arm_positions(r.session._position(), r.time)


@pytest.mark.parametrize("reason", ["operator stop", "新任务抢占", "急停"])
def test_stop_while_settling(tmp_path, reason):
    r = Rig(tmp_path)
    start = enter(r)
    arm_trace(r, lambda axes: axes["0"].update(moving=True))
    r.drive._blocker = lambda: reason if r.time-start > .07 else ""
    with pytest.raises(MotionError, match=reason):
        r.session._verified()
    assert r.time-start < .09


def jitter(r, start, shift=1.5, angle=.15, duration=.08):
    read = r.read
    def sample():
        item = read()
        elapsed = item.stamp-start
        if elapsed >= .075:
            item.pose = body_target(item.pose, left_mm=shift, yaw_deg=angle)
            if elapsed < .075+duration:
                item.velocity = (0., .018, .045)
        return item
    r.drive._read = sample


def test_recoil_throws_away_votes_and_waits_120_ms(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start)
    result = r.session._capture()
    assert len(set(result.stamps)) == 5
    assert min(result.stamps)/1e9 > start+.155+.119
    assert not any(r.vel_out)


def test_arm_pull_while_voting(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    def pull(axes):
        if .06 < r.time-start < .84:
            axes["2"].update(moving=True, pos=-89.32)
    arm_trace(r, pull)
    result = r.session._capture()
    assert min(result.stamps)/1e9 > start+.84+.10
    assert r.time-start < 1.3


@pytest.mark.parametrize("shift,angle", [(3.01, .1), (.3, -.501)])
def test_static_bump_is_fatal(tmp_path, shift, angle):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start, shift, angle)
    with pytest.raises(MotionError, match="静态采样时底盘未停稳.*v=.*shift=.*yaw="):
        r.session._capture()
    assert r.time-start < .10


def test_no_rebasing_on_repeated_recoil(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start)
    read = r.drive._read
    def second():
        item = read()
        if r.time-start > .31:
            item.pose = body_target(item.pose, left_mm=1.7)
        return item
    r.drive._read = second
    with pytest.raises(MotionError, match="shift=3.200 mm"):
        r.session._capture()


def test_chassis_never_settles(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start, duration=11.)
    with pytest.raises(MotionError, match="静态采样时底盘未停稳.*18.00 mm/s.*1.500 mm"):
        r.session._capture()
    assert 9.99 <= r.time-start <= 10.01


@pytest.mark.parametrize("duration", [2.6, 7.1, 10.1])
def test_pixel_recoil(tmp_path, duration):
    r = Rig(tmp_path)
    start = enter(r)
    def camera(layer):
        if r.captured["captured"] < start+duration:
            return dict(r.captured, stable=False, detail="余振 8.4 px")
        return r.captured
    r.session.align._frame = camera
    if duration < 10.:
        result = r.session._capture()
        assert len(set(result.stamps)) == 5
        assert min(result.stamps)/1e9 >= start+duration
        assert duration+.15 <= r.time-start < duration+.40
    else:
        with pytest.raises(MotionError, match="目标不稳定.*frames=.*detected=.*stable=0.*pending=.*detail=余振 8.4 px"):
            r.session._capture()
        assert 9.99 <= r.time-start <= 10.01


def test_no_frame_during_recoil_still_fails_in_1200_ms(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start, duration=2.)
    r.session.align._frame = lambda layer: {}
    with pytest.raises(MotionError, match="1.2 s"):
        r.session._capture()
    assert 1.2 <= r.time-start < 1.22


def test_absent_target_not_given_extra_time(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    r.lost = True
    with pytest.raises(MotionError, match="连续 5 帧未见目标"):
        r.session._capture()
    assert .19 <= r.time-start < .23


@pytest.mark.parametrize("angle,shift", [(0., 3.05), (-.51, 0.)])
def test_cannot_rebase_between_motion_and_first_exposure(tmp_path, angle, shift):
    r = Rig(tmp_path)
    enter(r)
    r.drive.move(body_target(r.true, left_mm=30.), exact=True, speed=.07)
    r.true = body_target(r.true, left_mm=shift, yaw_deg=angle)
    r.advance(.02)
    with pytest.raises(MotionError, match="静态采样时底盘未停稳.*shift=.*yaw="):
        r.session._capture()
    assert not any(r.vel_out)


def test_held_nonzero_command_is_not_recoil(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    r.drive.static_guard = lambda: "非零轮速指令" if r.time-start > .09 else ""
    with pytest.raises(MotionError, match="非零轮速指令"):
        r.session._capture()
    assert r.time-start < .11


@pytest.mark.parametrize("fault", ["fault", "target", "motor_ok"])
def test_capture_rejects_fault_during_recovery(tmp_path, fault):
    r = Rig(tmp_path)
    start = enter(r)
    jitter(r, start)
    def corrupt(axes):
        if r.time-start >= .12:
            axes["0"][fault] = dict(fault=1, target=129., motor_ok=False)[fault]
    arm_trace(r, corrupt)
    with pytest.raises(MotionError, match="Z 轴.*live=.*target=.*state=.*fault="):
        r.session._capture()
    assert r.time-start < .14


def test_recoil_after_each_stop_in_eight_step_calibration(tmp_path):
    from r1_mission import field_layout as fl
    r = Rig(tmp_path)
    layout = fl.default_layout()
    # Recreate the original tight calibration geometry with a real obstacle.
    layout["obstacles"]=[dict(id="fixture",shape="rect",x_mm=125,y_mm=1200,width_mm=50,height_mm=580)]
    r.field = fl.dynamic_field(layout)
    r.nominal = r.true = r.target = fl.locations(layout)["ROUGH"]
    r.readings.clear()
    r.update_odom()
    r.setup()
    last = {}
    def event(row):
        r.trace.append(row)
        if row["type"] == "move":
            last["time"] = r.time
    r.session.align.event = event
    def observe(layer):
        frame = r.captured
        if last and frame["captured"] < last["time"]+2.6:
            return dict(frame, stable=False, detail="回弹 7.8 px")
        return frame
    r.session.align._frame = observe
    def kick(axes):
        if last and r.time-last["time"] < .4:
            axes["2"].update(moving=True, pos=-89.29)
        elif any(r.vel_out) and r.vel_out[1]:
            axes["2"].update(pos=-88.6)
    arm_trace(r, kick)
    r.session.calibrate("micro")
    moves = [row for row in r.trace if row["type"] == "move"]
    assert len(moves) == 8 and not any(r.vel_out)
    assert r.store.read(r.layer)["micro_calibration"]["complete"]
    assert 15.6 < r.time-1. < 95.
    print("8 moves with recoil", round(r.time-1., 3), "s")
    for row in moves:
        dx, dy, a = [x-y for x,y in zip(row["actual"], row["requested"])]
        assert math.hypot(dx, dy) <= 2.5 and abs(a) <= .50
        assert row["min_clearance_mm"] >= 4.
        print(row["action"], row["seconds"], "s", round(math.hypot(dx,dy),4), "mm",
              round(abs(a),4), "deg", row["min_clearance_mm"], "mm clearance")


def test_alternating_moving_bit_cannot_renew_settle_deadline(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    def pull(axes):
        if (r.time-start) % .10 < .07:
            axes["0"].update(moving=True)
    arm_trace(r, pull)
    with pytest.raises(MotionError, match="Z 轴.*1.20 s"):
        r.session._verified()
    assert 1.19 < r.time-start <= 1.30


def test_ready_at_exact_photo_boundary(tmp_path):
    r = Rig(tmp_path)
    enter(r)
    def boundary(axes):
        axes["0"]["pos"] += .80
        axes["1"]["pos"] -= .80
        axes["2"]["pos"] += .50
    arm_trace(r, boundary)
    assert len(r.session._capture().stamps) == 5


def test_median_rejects_scattered_votes_even_with_stable_bit(tmp_path):
    r = Rig(tmp_path)
    start = enter(r)
    def scatter(layer):
        obs = r.captured
        dx = 4. if round(obs["captured"]/.04) % 2 else -4.
        pts = tuple((x+dx, y) for x, y in obs["centres"])
        return dict(obs, stable=True, centres=pts, detail="scattered votes")
    r.session.align._frame = scatter
    with pytest.raises(MotionError, match="目标不稳定.*detail=scattered votes"):
        r.session._capture()
    assert 9.99 <= r.time-start <= 10.01
