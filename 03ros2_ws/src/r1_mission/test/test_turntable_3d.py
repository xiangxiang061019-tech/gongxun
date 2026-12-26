"""Independent world-frame pinhole simulation, then the real 02 and 03 paths."""
from dataclasses import asdict
from itertools import product
import json
import math

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, AxisPose, PlaceView, WorkcellPoses
from r1_mission.below_grab import (predicted_jaw_uv, preview_below, solve_turntable_3d,
                                   turntable_3d_ready, wait_below)
from r1_mission.hand_eye import fit_ring_motion_scan, solve_from_scan_and_drop, validate_scan
from test_below_grab import make_runner

VIEWS_3D = [(100., 20., 90.), (120., 0., 90.), (100., 20., 105.)]
WINDOW = (960., 176., 580.)
H, F, TABLE, BLOCK = 373.62, 373.62 * 2.835, 34.11, 60.07


def rotate(point, degrees):
    x, y = point
    a = math.radians(degrees)
    return (math.cos(a)*x - math.sin(a)*y, math.sin(a)*x + math.cos(a)*y)


def tip(x, r):
    return rotate((180. + x, 0.), r - 90.)


class Camera:
    """World axes in mm. Optical axis intersects the floor 200 mm ahead of O."""
    def __init__(self, sign=1, follows=True, mount=-77.06, skew=0., ring_tilt=0.):
        self.ring_tilt = ring_tilt
        self.sign, self.follows, self.mount, self.skew = sign, follows, mount, skew

    def project(self, world, elevation, view):
        # Translate the camera center in world coordinates, then take dot
        # products along its two sensor axes. No production projections here.
        z, extension, yaw = view
        ax, ay = rotate((extension if self.follows else 0., 0.), self.skew)
        ox, oy = rotate((200. + ax, ay), yaw - 90.)
        px, py = world[0] - ox, world[1] - oy
        u_axis = rotate((1., 0.), yaw - 90. - self.sign*self.mount)
        v_axis = rotate((0., self.sign), yaw - 90. - self.sign*self.mount)
        focal_scale = F / (H + z - 150. - elevation)
        return [960. + (px*u_axis[0] + py*u_axis[1])*focal_scale,
                540. + (px*v_axis[0] + py*v_axis[1])*focal_scale]

    def row(self, z=150., x=0., r=90.):
        return dict(z=z, x=x, r=r, centres=[
            self.project((199.+dx, dy), 0., (z, x, r))
            for dx, dy in (rotate((0., y), self.ring_tilt) for y in (-150., 0., 150.))])

    def poses(self, view=VIEWS_3D[0], old=True):
        scan = fit_ring_motion_scan(self.row(), self.row(z=120.), self.row(r=80.),
                                    self.row(r=100.), self.row(x=25.))
        drop = self.project(tip(25., 90.), BLOCK, (150., 0., 90.))
        model = solve_from_scan_and_drop(scan, drop, 25., 90., BLOCK)
        if old:
            scan.pop("x_shift_dir", None)
        assert model.L0_mm == pytest.approx(180.)
        assert model.s_r == self.sign
        p = WorkcellPoses(turntable_view=AxisPose(*view), place_view=PlaceView(150., 0., 90.),
                          hand_eye=asdict(model), hand_eye_scan=json.loads(json.dumps(scan)),
                          limits=dict(x=dict(min_limit=0., max_limit=79.),
                                      r=dict(min_limit=-110., max_limit=165.),
                                      z=dict(min_limit=0., max_limit=150., safe=75.)),
                          auto_safe_z=140., work_z=dict(ground_layer1_z=6.01,
                          ground_layer2_z=66.08, tray_work_z=115.))
        p.hand_eye_reference = dict(view_pose=dict(scan["view_pose"]), ring_centers_px=scan["ring_centers_px"])
        p.below_grab.grab_z_mm, p.below_grab.grab_z_saved = 40.12, True
        p.tray_turntable.load_pose.saved, p.tray_turntable.load_pose.work_z = True, 115.
        p.tray_turntable.load_pose.safe_z, p.tray_turntable.captured_mask = 140., 7
        return p


def item(uv, stamp=1.):
    return dict(center_x=uv[0], center_y=uv[1], captured=stamp, color_id=1)


def accuracy(camera, view, old):
    p = camera.poses(view, old)
    z, x, r = view
    assert turntable_3d_ready(p)
    assert ("x_shift_dir" in p.hand_eye_scan) == (camera.follows and not old)
    expected = camera.project(tip(x, r), TABLE + BLOCK, view)
    assert predicted_jaw_uv(p) == pytest.approx(expected)
    # Give the legacy method an exact UV teach and both correct signs.
    cfg = p.below_grab
    cfg.target_u, cfg.target_v = expected
    cfg.polar_l0_mm, cfg.sign_r = 180., camera.sign
    errors = []
    for tx, delta in [(32., -9.), (42., 0.), (34., 8.)]:
        target = tip(tx, r + delta)
        uv = [round(q) for q in camera.project(target, TABLE + BLOCK, view)]
        sx, sr, ok, reason, meta = solve_turntable_3d(p, *uv)
        assert ok, reason
        assert meta["D_top_mm"] == pytest.approx(H + z - 150. - TABLE - BLOCK)
        assert meta["ppm_top"] == pytest.approx(F/meta["D_top_mm"])
        hit = preview_below(p, WINDOW, [item(uv)], 1, 1.)
        assert hit["ok"] and hit["mode"] == "3d_hand_eye", hit
        assert (hit["x_mm"], hit["r_deg"]) == (sx, sr)
        assert math.dist(tip(sx, sr), target) < .5
        lx, lr, valid, _ = cfg.solve(*uv, p.turntable_view, p.limits)
        errors.append((math.dist(tip(sx, sr), target), math.dist(tip(lx, lr), target), valid))
    return errors


def grid():
    return product((-1, 1), (False, True), (-77.06, -110., 68., 33.), VIEWS_3D, (False, True))


@pytest.mark.parametrize("sign,follows,angle,view,old", list(grid()))
def test_world_to_pixel_to_jaw(sign, follows, angle, view, old):
    rows = accuracy(Camera(sign, follows, angle), view, old)
    if view == VIEWS_3D[0] and angle == -77.06 and old:
        assert all(valid and legacy > 10. for _, legacy, valid in rows)


def test_measured_nonradial_direction_and_jaw_ranking():
    cam = Camera(skew=14.)
    p = cam.poses(old=False)
    d = p.hand_eye_scan["x_shift_dir"]
    assert d == pytest.approx(rotate((-1., 0.), -77.06+14.))
    near, far = (cam.project(tip(x, 90.), TABLE+BLOCK, VIEWS_3D[0]) for x in (21., 49.))
    p.below_grab.target_u, p.below_grab.target_v = far
    p.below_grab.offset_x_mm, p.below_grab.offset_r_deg = 1.1, -.7
    q = preview_below(p, WINDOW, [item(far), item(near)], 1, 1.)
    assert q["ok"] and (q["x_mm"], q["r_deg"]) == (22.1, 89.3)
    assert solve_turntable_3d(p, *far)[:3] == (50.1, 89.3, True)


@pytest.mark.parametrize("bad", [None, [], [1], [1, 0, 0], [0, 0], [2, 1], ["1", 0],
                                 [True, 0], [1, math.nan], [math.inf, 0]])
def test_invalid_px(bad):
    p = Camera().poses()
    p.hand_eye_scan["x_shift_dir"] = bad
    with pytest.raises(ValueError):
        validate_scan(p.hand_eye_scan)
    assert not turntable_3d_ready(p)


def test_missing_z3_and_reference_and_top_level_z1():
    p = Camera().poses()
    p.work_z.pop("ground_layer2_z")
    p.hand_eye_reference = {}
    p.work_z["turntable_grab_z"] = 40.12
    p.below_grab.grab_z_saved = False
    for h, actual in ((-5., 20.), (60.07, 60.07), (500., 120.)):
        p.height_model.material_height_mm = h
        assert solve_turntable_3d(p, 960., 540.)[-1]["D_top_mm"] == pytest.approx(H-50.-TABLE-actual)
    p.hand_eye_scan["cam_on_x"] = None
    p.turntable_view.x = .5
    assert turntable_3d_ready(p)
    p.turntable_view.x = .501
    assert not turntable_3d_ready(p)


@pytest.mark.parametrize("why,reason", [
    ("near", "D_top"), ("far", "D_top"), ("unknown", "X 行程未测随动方向"),
    ("z1", "Z1"), ("z2", "Z2"), ("high", "安全高度"), ("offset_x", "微调"),
    ("offset_r", "微调"), ("view", "观测位"), ("scan", "不匹配"), ("ref", "不匹配"),
    ("no_model", "手眼"), ("no_scan", "扫描"), ("x", "x_out_of_range"),
    ("r", "r_out_of_range"), ("pivot", "target_behind_pivot"), ("nan", "non_finite")])
def test_no_downgrade_or_motion(why, reason):
    cam = Camera()
    p = cam.poses()
    p.below_grab.uv_saved = True
    uv = cam.project(tip(35., 98.), TABLE+BLOCK, VIEWS_3D[0])
    if why == "near": p.hand_eye_scan["H_cam_mm"] = 150.
    if why == "far":
        p.hand_eye_scan["H_cam_mm"] = 900.
        p.work_z.update(ground_layer1_z=90., ground_layer2_z=110.)
        p.turntable_view.z = 150.
    if why == "unknown": p.hand_eye_scan["cam_on_x"] = None
    if why == "z1": p.below_grab.grab_z_saved = False
    if why == "z2": p.work_z.pop("ground_layer1_z")
    if why == "high": p.below_grab.grab_z_mm = 101.
    if why == "offset_x": p.below_grab.offset_x_mm = -15.01
    if why == "offset_r": p.below_grab.offset_r_deg = 5.01
    if why == "view": p.hand_eye_scan["view_pose"]["x"] = .1
    if why == "scan": p.hand_eye_scan["u_O"] += 1.
    if why == "ref": p.hand_eye_reference["ring_centers_px"][1][1] += 1.
    if why == "no_model": p.hand_eye = {}
    if why == "no_scan": p.hand_eye_scan = {}
    if why == "x": p.limits["x"]["max_limit"] = 34.999
    if why == "r": p.limits["r"]["max_limit"] = 97.999
    if why == "pivot": uv = cam.project((0., 0.), TABLE+BLOCK, VIEWS_3D[0])
    if why == "nan": uv = (math.nan, 42.)
    _, _, ok, message, _ = solve_turntable_3d(p, *uv)
    assert not ok and reason in message
    calls = []
    arm = ArmWorkcellExecutor(p, lambda *a: calls.append(a), None, None)
    for dry in (True, False):
        with pytest.raises((RuntimeError, ValueError), match=reason):
            arm.pick_below_uv_to_tray(*uv, 0, dry_run=dry)
    assert not calls


@pytest.mark.parametrize("circle", [(960., 560., 400.), (0., 100., 400.), (960., 100., 80.)])
def test_outside_never_qualifies(circle):
    p = Camera().poses()
    p.below_grab.wait_timeout_s = .16
    clock = [10.]
    def advance(dt):
        clock[0] += dt
    with pytest.raises(RuntimeError, match="未在下方窗口"):
        wait_below(p, circle, 1, lambda: [item((960., 540.), clock[0])],
                   lambda: None, lambda: clock[0], advance, "红")


@pytest.mark.parametrize("batch", [1, 2])
def test_match_real_station_session_and_three_picks(tmp_path, batch, monkeypatch):
    h = make_runner(tmp_path, batch)
    p = h.poses
    saved = Camera().poses()
    p.place_view, p.hand_eye_scan, p.hand_eye = saved.place_view, saved.hand_eye_scan, saved.hand_eye
    p.limits["z"]["max_limit"] = 150.
    p.below_grab.uv_saved = False
    p.below_grab.grab_z_mm = 40.12
    p.work_z = dict(saved.work_z, turntable_grab_z=40.12, tray_work_z=19.)
    monkeypatch.setattr(type(p.below_grab), "solve", lambda *a: pytest.fail("UV fallback"))
    h.runner.run_raw_pick(h.batch)
    assert h.progress == [1, 2, 3]
    assert h.moves.count((2, 0, 4012)) == 3
    assert [v for op, _, v in h.moves if op == 28] == [682, 2048, 3413]
    for u, v, slot in h.feeds:
        x, r, ok, _, _ = solve_turntable_3d(p, u, v)
        assert ok and (2, 1, round(x*100)) in h.moves and (2, 2, round(r*100)) in h.moves


def test_error_summary():
    all_rows = [row for a, b, c, view, old in grid() for row in accuracy(Camera(a,b,c), view, old)]
    real = accuracy(Camera(), VIEWS_3D[0], True)
    print("Synthetic integer-pixel 3D error mm", len(all_rows), "max", max(e[0] for e in all_rows),
          "legacy out of range", sum(not e[2] for e in all_rows))
    print("Site geometry (3D mm, legacy mm, legacy in limits)", real)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("angle,delta", [(176., 12.), (-175., -10.)])
def test_wrap_camera_branch_cut_without_wrapping_arm_limit(sign, angle, delta):
    # Keep left-to-right ring order through the +/-10 degree scan. The tip
    # still crosses atan2's branch cut for both image handedness choices.
    cam = Camera(sign, True, angle, ring_tilt=45.)
    delta *= sign
    p = cam.poses()
    uv = cam.project(tip(25., 90.+delta), TABLE+BLOCK, VIEWS_3D[0])
    assert solve_turntable_3d(p, *uv)[:3] == (25., 90.+delta, True)
    p.limits["r"] = dict(min_limit=85., max_limit=95.)
    assert solve_turntable_3d(p, *uv)[3] == "r_out_of_range"


def test_both_exact_trim_limits_and_ui_preview_are_pure():
    p = Camera().poses()
    p.below_grab.offset_x_mm = 15.
    p.below_grab.offset_r_deg = -5.
    p.below_grab.still_dwell_s = "0.25"
    snapshot = asdict(p)
    jaw = predicted_jaw_uv(p)
    assert solve_turntable_3d(p, *jaw)[:3] == (35., 85., True)
    preview = preview_below(p, WINDOW, [], 1, 1.)
    assert not preview["ok"] and preview["ppm_top"] == pytest.approx(F/229.44)
    assert asdict(p) == snapshot
