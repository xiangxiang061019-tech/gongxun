"""Arm-mounted camera. Offline encoder, frame and service boundary checks."""
import pytest

from r1_mission.hand_eye import calibrate, sample_plan, stable_pixel
from test_hand_eye_settle import Calibration


@pytest.mark.parametrize("view", [(0., 90., 150.), (3., 33., 83.), (12., 8., 125.)])
def test_every_exposure_uses_the_taught_view(tmp_path, view):
    b = Calibration(tmp_path)
    b.p.place_view.x, b.p.place_view.r, b.p.place_view.z = view
    x, r, z = view
    safe = b.p.auto_safe_z
    points = [(10., r), (55., r), (45., r-20), (45., r+20)]
    assert sample_plan(b.p.limits, r) == points
    commands, pictures = [], []
    goto, lift = b.arm.move_xr, b.arm.move_z
    def move_xr(x, r, h):  # no park=True override is permitted
        commands.append(("xr", x, r, h))
        goto(x, r, h)
    def move_z(h):
        commands.append(("z", h))
        lift(h)
    b.arm.move_xr, b.arm.move_z = move_xr, move_z
    for name in ("gripper_open", "gripper_close"):
        def action(name=name, original=getattr(b.arm, name)):
            commands.append((name,))
            original()
        setattr(b.arm, name, action)
    def vision(mode):
        commands.append(("mode", mode))
        b.modes.append(mode)
    def frame():
        assert b.modes[-1] == "material_pickup"
        pictures.append((b.n, tuple(b.axes[i]["pos"] for i in "120")))
        b.advance(.001)
        hit, = b.frame()
        return [dict(hit, color_id=5, center_y=1000.), hit]
    result = calibrate(b.arm, 0, frame, vision, b.progress)
    assert pictures == [(j, view) for j in range(1, 5) for _ in range(5)]
    assert b.released == points and result.rms_mm < 1e-6 and result.calib_view_z_mm == z
    expected = []
    for px, pr in points:
        to_block = [("z", safe), ("xr", px, pr, safe), ("z", 6.01)]
        expected.extend([*to_block, ("gripper_open",), ("z", safe), ("xr", x, r, safe),
                         ("z", z), ("mode", "material_pickup"), ("mode", "idle"),
                         *to_block, ("gripper_close",), ("z", safe)])
    assert commands == expected


@pytest.mark.parametrize("view_r,center", [(90., 90.), (65., 65.), (5., 40.), (126., 110.)])
def test_plan_centers_and_clamps(view_r, center):
    limits = dict(x=dict(min_limit=4., max_limit=50.),
                  r=dict(min_limit=20., max_limit=130.))
    d = min(20., center-25., 125.-center)
    assert sample_plan(limits, view_r) == [(12., center), (40., center),
                                            (40., center-d), (40., center+d)]
    if view_r == 90.:
        assert sample_plan(limits) == sample_plan(limits, view_r)


def test_invalid_view_and_insufficient_span_fail_before_release(tmp_path):
    b = Calibration(tmp_path)
    b.p.place_view.x = 200.
    with pytest.raises(ValueError):
        b.run()
    b.p.place_view.x = 0.
    b.p.limits["x"]["max_limit"] = 26.
    with pytest.raises(ValueError, match="标定跨度"):
        b.run()
    assert not b.calls and not b.modes


def detect(colors, selection):
    seen = []
    clock = [0.]
    def read():
        clock[0] += .001
        seen.append(clock[0])
        return [dict(color_id=c, center_x=100.+c, center_y=200.+c, stable=True,
                     captured=clock[0]) for c in colors]
    def sleep(dt):
        clock[0] += dt
    picked = stable_pixel(read, selection, lambda: None, lambda: clock[0], sleep, .3)
    assert len(seen) == 5
    return picked


@pytest.mark.parametrize("color", [1, 2, 3, 4, 6])
def test_automatic_rejects_black_wheel_but_accepts_unique_material(color):
    assert detect([5, color, 5], 0) == (color, (100.+color, 200.+color))


@pytest.mark.parametrize("colors,selection", [([5], 0), ([1, 5, 2], 0), ([4, 4, 5], 0),
                                               ([5, 5], 5), ([2, 5], 1)])
def test_wheel_alone_or_ambiguous_material_cannot_lock(colors, selection):
    with pytest.raises(RuntimeError, match="唯一"):
        detect(colors, selection)


def test_explicit_black_still_selects_black():
    assert detect([1, 5], 5) == (5, (105., 205.))


def test_last_exposure_drift_cancels_before_repick(tmp_path):
    b = Calibration(tmp_path)
    def frame():
        b.advance(.001)
        result = b.frame()
        if b.frames == 5:
            b.shift((0., .81, 0.))
        return result
    with pytest.raises(RuntimeError, match="拍照位位置偏差过大"):
        calibrate(b.arm, 4, frame, b.modes.append, b.progress)
    assert b.modes == ["material_pickup", "idle"] and b.frames == 5
    assert [ax for op, ax, _ in b.calls if op == 20] == [2]
