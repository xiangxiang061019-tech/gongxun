"""Offline replay of the reported READY / stale echo / Z descent sequence."""
import pytest

from r1_mission import hand_eye
from r1_mission.arm_executor import _needs_move
from r1_mission.workcell_geometry import model_for
from test_hand_eye_r53 import Bench


@pytest.mark.parametrize("axis", [0, 1, 2])
@pytest.mark.parametrize("key", [str, int])
def test_echo_and_arrival_are_independent(axis, key):
    info = dict(state_name="READY", moving=False, pos=89.66)
    fb = {key(axis): info}
    assert not _needs_move(fb, axis, 90.)  # legacy position-only report
    info.update(target=0., arrived=True)
    assert _needs_move(fb, axis, 90.)
    info.update(target=90., arrived=False)
    assert _needs_move(fb, axis, 90.)
    info.update(arrived=True)
    assert not _needs_move(fb, axis, 90.)
    info.update(pos=89.64)
    assert _needs_move(fb, axis, 90.)


@pytest.mark.parametrize("field,value", [("target", 0.), ("arrived", False)])
def test_wait_for_new_lock_before_descending(tmp_path, field, value):
    b = Bench(tmp_path)
    b.p.place_view.r = 90.
    b.axes["2"].update(pos=89.66, target=90., arrived=True)
    b.axes["2"][field] = value
    b.p.move_timeout_s = .15
    def refuse(op, axis, *args):
        response = b.send(op, axis, *args)
        if op == 2 and axis == 2:
            b.axes["2"][field] = value
        return response
    b.arm._send_arm_cmd = refuse
    with pytest.raises(RuntimeError, match="timed out"):
        hand_eye.calibrate(b.arm, 4, lambda: [], lambda _: None, lambda *a: None)
    assert (2, 2, 9000) in b.calls and (3, 2, 0) in b.calls
    assert not any(op == 20 or (op, axis) == (2, 0) for op, axis, _ in b.calls)


class Calibration(Bench):
    """The simulated encoder can drift after Z descent and during the five frames."""
    def __init__(self, tmp_path):
        super().__init__(tmp_path)
        self.axes["2"].update(pos=89.66, target=0., arrived=True)
        self.p.work_z["ground_layer1_z"] = 6.01
        self.p.auto_safe_z = 130.  # distinct from the 125 mm camera height
        self.p.place_view.x, self.p.place_view.r = 0., 90.
        self.true = model_for(self.p)
        self.phase, self.n = "", 0
        self.offset = {}
        self.spread = (0., 0., 0.)
        self.modes, self.released = [], []
        self.frames = 0
        self.p.move_timeout_s = .2

    def shift(self, deviations):
        for i, delta in zip("120", deviations):
            axis = self.axes[i]
            axis["pos"] = round(axis["target"] + delta, 2)

    def send(self, op, axis, val, speed, accel):
        response = super().send(op, axis, val, speed, accel)
        if op == 2 and axis == 2 and self.phase == "返回拍照位":
            self.axes["2"]["pos"] += self.spread[1]
        if op == 2 and axis == 0:
            if val == 601:
                dx, dr, dz = self.offset.get(self.phase, (0., 0., 0.))
                x, r = hand_eye.sample_plan(self.p.limits, self.p.place_view.r)[self.n-1]
                for i, reading in zip("120", (x+dx, r+dr, 6.01+dz)):
                    self.axes[i]["pos"] = round(reading, 2)
            elif self.phase == "返回拍照位" and val == round(self.p.place_view.z*100):
                self.shift(self.spread)
        if op == 20 and axis == 2:
            self.released.append((self.axes["1"]["pos"], self.axes["2"]["pos"]))
        return response

    def progress(self, n, phase):
        self.n, self.phase = n, phase

    def frame(self):
        self.frames += 1
        u, v = self.true.forward(*self.released[-1])
        return [dict(captured=self.time, color_id=4, center_x=u, center_y=v, stable=True)]

    def run(self):
        return hand_eye.calibrate(self.arm, 4, self.frame, self.modes.append, self.progress)


def test_relock_then_fit_four_actual_points(tmp_path, monkeypatch):
    b = Calibration(tmp_path)
    b.offset = {"放料": (-.01, -.5, 0.), "夹回": (.8, 1., -.8)}
    b.spread = (.8, .8, .5)
    used = []
    fit = hand_eye.fit_hand_eye
    def record(samples, view):
        used.extend((x, r) for x, r, _, _ in samples)
        return fit(samples, view)
    monkeypatch.setattr(hand_eye, "fit_hand_eye", record)
    result = b.run()
    assert b.calls.index((2, 2, 9000)) < b.calls.index((2, 0, 601))
    assert used == b.released and used[0] == (9.99, 89.50)
    assert result.L0_mm == pytest.approx(b.true.L0_mm) and result.rms_mm < 1e-6
    assert b.modes == ["material_pickup", "idle"]*4
    assert [a for op,a,_ in b.calls if op == 20] == [2,0]*4


@pytest.mark.parametrize("phase", ["放料", "夹回"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_work_boundaries_inclusive(tmp_path, phase, sign):
    b = Calibration(tmp_path)
    b.offset[phase] = (.8*sign, sign, .8*sign)
    b.spread = (.8*sign, .8*sign, .5*sign)
    assert b.run().rms_mm < 1e-6


@pytest.mark.parametrize("phase", ["放料", "夹回"])
@pytest.mark.parametrize("delta", [(.81, 0, 0), (-.01, -1.01, 0), (0, 0, -.81)])
def test_work_over_limit_reports_readback_and_preserves_grip(tmp_path, phase, delta):
    b = Calibration(tmp_path)
    b.offset[phase] = delta
    with pytest.raises(RuntimeError) as err:
        b.run()
    x, r, z = [a+d for a,d in zip((10,90,6.01), delta)]
    assert f"采样位位置偏差过大 (X={x:.2f}/10.00, R={r:.2f}/90.00, Z={z:.2f}/6.01)" in str(err.value)
    assert [a for op,a,_ in b.calls if op == 20] == ([] if phase=="放料" else [2])


@pytest.mark.parametrize("delta", [(.81,0,0), (0,-.81,0), (0,0,-.51), (1.51,0,0), (0,2.01,0)])
@pytest.mark.parametrize("late", [False, True])
def test_view_drift_during_acquisition_stops_before_repick(tmp_path, delta, late):
    b = Calibration(tmp_path)
    if late:
        frame = b.frame
        def drift():
            if b.frames == 2:
                b.shift(delta)
            return frame()
        b.frame = drift
    else:
        send = b.arm._send_arm_cmd
        def drift_after_z(op, axis, val, speed, accel):
            response = send(op, axis, val, speed, accel)
            if b.phase == "返回拍照位" and (op, axis) == (2, 0):
                b.shift(delta)
            return response
        b.arm._send_arm_cmd = drift_after_z
    with pytest.raises(RuntimeError, match=r"拍照位位置偏差过大 \(X=.*?/0.00, R=.*?/90.00, Z=.*?/125.00\)"):
        b.run()
    assert [a for op,a,_ in b.calls if op == 20] == [2]
    assert b.modes == (["material_pickup","idle"] if late else [])


def test_regular_move_does_not_inherit_park_tolerance(tmp_path):
    b = Calibration(tmp_path)
    b.phase = "返回拍照位"
    b.spread = (0., 1.51, 0.)
    with pytest.raises(RuntimeError, match="timed out"):
        b.arm.move_xr(5., 0., 125.)


def test_unconfirmed_arrival_cannot_use_safe_z_shortcut(tmp_path):
    b = Bench(tmp_path)
    b.axes["0"].update(pos=124.98, target=125., arrived=False)
    def confirm(*args):
        response = b.send(*args)
        b.axes["0"]["arrived"] = True
        return response
    b.arm._send_arm_cmd = confirm
    b.arm.move_xr(20., 89.97, 125.)
    assert b.calls == [(2, 0, 12500)]
    b.arm.move_xr(20., 89.97, 125.)
    assert b.calls == [(2, 0, 12500)]
