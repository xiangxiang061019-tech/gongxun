"""Exercise the real tray sequence with a simulated servo and monotonic clock."""
import json

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, WorkcellPoses, load_workcell_poses


OPEN, CLOSED = 1809, 2726


class TrayBench:
    """Record wire commands and timestamps, including the first lift after close."""

    def __init__(self, feedback, poses=None, mask=7):
        self.time = 10.
        self.close_at = None
        self.calls = []
        self.feedback = feedback
        self.cal = dict(captured_mask=mask, open_raw=OPEN, closed_raw=CLOSED)
        self.axes = {str(i): dict(pos=v, homed=True, moving=False, state_name="READY")
                     for i, v in enumerate((90., 20., -85.))}
        poses = poses or WorkcellPoses()
        tray = poses.tray_turntable
        tray.load_pose.saved = True
        tray.load_pose.safe_z, tray.load_pose.work_z = 90., 19.
        tray.captured_mask, tray.settle_s = 7, .02
        self.arm = ArmWorkcellExecutor(poses, self.send, self.read_axes, self.read_grip,
                                       now_fn=lambda: self.time, sleep_fn=self.advance)

    def advance(self, dt):
        self.time += dt

    def send(self, op, axis, target, speed, accel):
        self.calls.append((op, axis, target, speed, self.time))
        if op == 2:
            self.axes[str(axis)]["pos"] = target / 100.
            self.advance(.001)
        if (op == 20 and axis == 0) or (op == 9 and target == CLOSED):
            self.close_at = self.time
        return True, "ok"

    def read_axes(self):
        return {k: dict(v, rx_mono=self.time) for k, v in self.axes.items()}

    def read_grip(self):
        if self.feedback is None:
            return {}, self.cal
        if self.close_at is None:
            return dict(moving=False, pos=OPEN, speed=0, rx_mono=self.time), self.cal
        return self.feedback(self.time - self.close_at, self.time), self.cal

    def pick(self):
        self.arm.tray_action(0, "test_pick")
        assert self.calls[-1][:3] == (2, 0, 9000)
        return self.calls[-1][-1] - self.close_at

    def assert_no_lift(self):
        assert self.close_at is not None and self.axes["0"]["pos"] == 19.
        assert not any(op == 2 and axis == 0 and t >= self.close_at for op, axis, _, _, t in self.calls)


@pytest.mark.parametrize("mask,expected", [(7, [(20, 2, 0), (20, 0, 0)]),
                                           (0, [(9, 0, OPEN), (9, 0, CLOSED)])])
def test_calibrated_speed_on_wire_and_empty_feedback(tmp_path, mask, expected):
    path, cal = tmp_path / "workcell_poses.json", tmp_path / "arm_calibration.json"
    path.write_text(json.dumps({"grip_speed": 320}))
    cal.write_text(json.dumps({"gripper": {"speed": 4095}}))
    poses = load_workcell_poses(path, calibration_path=cal, selected="tray_turntable")
    assert poses.grip_speed == 4095
    bench = TrayBench(None, poses, mask)
    delay = bench.pick()
    assert [c[:4] for c in bench.calls if c[0] in (9, 20)] == [(*cmd, 4095) for cmd in expected]
    assert poses.grip_settle_s <= delay < poses.grip_settle_s + .031
    assert json.loads(path.read_text()) == {"grip_speed": 320}


@pytest.mark.parametrize("method,args", [("pick_below_uv_to_tray", (960., 540., 0)),
                                         ("place_tray_to_ring", (0, 1)), ("pick_ring_to_tray", (1, 0))])
def test_shared_pick_and_place_use_calibrated_speed(tmp_path, method, args):
    cal = tmp_path / "arm_calibration.json"
    cal.write_text(json.dumps({"gripper": {"speed": 4095}}))
    poses = load_workcell_poses(tmp_path / "workcell_poses.json", calibration_path=cal)
    if method == "pick_below_uv_to_tray":
        poses.below_grab.uv_saved = poses.below_grab.grab_z_saved = True
    bench = TrayBench(None, poses)
    getattr(bench.arm, method)(*args)
    assert [(axis, speed) for op, axis, _, speed, _ in bench.calls if op == 20] == [
        (2, 4095), (0, 4095), (2, 4095)]
    assert [speed for op, _, _, speed, _ in bench.calls if op == 28] == [poses.tray_turntable.speed]


@pytest.mark.parametrize("speed", [-1, 4096, 3.5, True, "4095", None])
def test_bad_calibration_falls_back_and_valid_zero_is_reloaded(tmp_path, speed):
    path, cal = tmp_path / "workcell_poses.json", tmp_path / "arm_calibration.json"
    cal.write_text(json.dumps({"gripper": {"speed": speed}}))
    assert load_workcell_poses(path, calibration_path=cal).grip_speed == 400
    path.write_text(json.dumps({"grip_speed": 680}))
    assert load_workcell_poses(path, calibration_path=cal).grip_speed == 680
    cal.write_text(json.dumps({"gripper": {"speed": 0}}))
    assert load_workcell_poses(path, calibration_path=cal).grip_speed == 0


def test_slow_close_waits_for_stop_then_holds_before_tray_lift():
    stopped = []
    def feedback(dt, now):
        if dt < .85:
            return dict(moving=True, pos=OPEN + int(900*dt), speed=250, rx_mono=now)
        stopped.append(now)
        return dict(moving=False, pos=CLOSED, speed=0, rx_mono=now)
    bench = TrayBench(feedback)
    delay = bench.pick()
    assert .97 - 1e-9 <= delay < 1.04
    assert bench.calls[-1][-1] - stopped[0] >= .12 - 1e-9


def test_old_idle_frame_does_not_release_z_before_motion():
    def feedback(dt, now):
        if dt < .63:
            return dict(moving=False, pos=OPEN, speed=0, rx_mono=bench.close_at)
        return dict(moving=dt < .81, pos=CLOSED, rx_mono=now)
    bench = TrayBench(feedback)
    assert .93 - 1e-9 <= bench.pick() < 1.01


def test_fresh_idle_at_target_waits_for_grace_even_with_zero_speed():
    bench = TrayBench(None)
    bench.arm._read_gripper_state = lambda: (dict(moving=False, pos=CLOSED, speed=0, rx_mono=bench.time),
                                             bench.cal)
    bench.arm.gripper_close()
    assert .67 - 1e-9 <= bench.time - bench.close_at < .74


def test_stopped_between_samples_detected_by_position_change():
    bench = TrayBench(lambda dt, now: dict(moving=False, pos=OPEN+8, rx_mono=now))
    assert .12 <= bench.pick() < .25


def test_clamped_material_with_moving_bit_still_set():
    def feedback(dt, now):
        if dt < .41:
            return dict(moving=True, speed=200, pos=OPEN + int(dt*2000), rx_mono=now)
        return dict(moving=True, speed=0, pos=CLOSED+12, rx_mono=now)
    bench = TrayBench(feedback)
    assert .41 + .18 + .12 - 1e-9 <= bench.pick() < .82


def test_zero_speed_window_restarts_after_stale_gap():
    def feedback(dt, now):
        stamp = min(now, bench.close_at+.13) if dt < .84 else now
        return dict(moving=True, speed=0, pos=CLOSED+12, rx_mono=stamp)
    bench = TrayBench(feedback)
    assert .84 + .18 + .12 - 1e-9 <= bench.pick() < 1.23


def test_motion_resuming_during_hold_requires_another_stop():
    def feedback(dt, now):
        return dict(moving=.06 <= dt < .68, pos=CLOSED, rx_mono=now)
    bench = TrayBench(feedback)
    assert .80 - 1e-9 <= bench.pick() < .85


def test_no_speed_feedback_accepts_motion_then_stop_without_displacement():
    bench = TrayBench(lambda dt, now: dict(moving=dt < .16, pos=OPEN, rx_mono=now))
    assert .28 - 1e-9 <= bench.pick() < .33


def test_open_requires_stopped_feedback_and_respects_longer_deadline():
    bench = TrayBench(None, WorkcellPoses(grip_settle_s=.75))
    bench.arm._read_gripper_state = lambda: (dict(moving=True, speed=0, pos=OPEN, rx_mono=bench.time),
                                             bench.cal)
    with pytest.raises(RuntimeError, match="夹爪"):
        bench.arm.gripper_open()
    assert bench.time - bench.calls[0][-1] == pytest.approx(3.)


@pytest.mark.parametrize("problem", ["moving", "drift", "frozen", "lost", "stale", "future", "no_speed"])
def test_unconfirmed_grip_times_out_at_work_height(problem):
    def feedback(dt, now):
        if problem == "moving":
            return dict(moving=True, speed=40, pos=CLOSED, rx_mono=now)
        if problem == "drift":
            return dict(moving=True, speed=0, pos=OPEN+int(dt*50), rx_mono=now)
        if problem == "no_speed":
            return dict(moving=True, pos=CLOSED, rx_mono=now)
        if problem == "lost":
            return {}
        if problem == "frozen":
            return dict(moving=True, pos=CLOSED, speed=0, rx_mono=bench.close_at+.01)
        stamp = now - .61 if problem == "stale" else now + .01
        return dict(moving=False, pos=CLOSED, rx_mono=stamp)
    bench = TrayBench(feedback)
    with pytest.raises(RuntimeError, match="夹爪"):
        bench.pick()
    assert 2. - 1e-9 <= bench.time - bench.close_at < 2.04
    bench.assert_no_lift()


def test_stop_during_pressure_hold_cancels_lift():
    bench = TrayBench(lambda dt, now: dict(moving=False, pos=CLOSED, rx_mono=now))
    bench.arm._stop_requested = lambda: bench.close_at is not None and bench.time - bench.close_at >= .07
    with pytest.raises(RuntimeError, match="stopped"):
        bench.pick()
    assert bench.time - bench.close_at < .12
    bench.assert_no_lift()
