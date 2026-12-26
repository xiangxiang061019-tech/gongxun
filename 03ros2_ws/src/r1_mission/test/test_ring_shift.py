"""Independent 3-D pinhole projection and the real arm executor. No ROS."""
import math
import random
from dataclasses import asdict

import pytest

from r1_mission.hand_eye import (
    HandEye, fit_ring_motion_scan, calibrate_single_drop, scan_rings,
    solve_from_scan_and_ring, solve_from_scan_and_drop, validate_scan,
)
from test_hand_eye_r53 import Bench


class Camera:
    rings = [(-150., -202.), (0., -202.), (150., -202.)]

    def __init__(self, sign, on_x, view_z=150.):
        self.sign, self.on_x, self.view_z = sign, on_x, view_z

    def jaw(self, x, r):
        angle = math.radians(self.sign*(r-90.))
        return (180.+x)*math.sin(angle), -(180.+x)*math.cos(angle)

    def pixel(self, point, pose, h=0.):
        # Rotate a fixed point into the arm frame, then translate into
        # the camera frame. Camera mount has lateral and radial offsets.
        x, y = point
        phi = math.radians(self.sign*(pose["r"]-90.))
        cam_x = math.cos(phi)*x + math.sin(phi)*y + 14.
        cam_y = -math.sin(phi)*x + math.cos(phi)*y + 165. + (pose["x"] if self.on_x else 0.)
        depth = 375. + pose["z"]-self.view_z-h
        u, v = 952.+930.*cam_x/depth, 524.+930.*cam_y/depth
        assert 0 < u < 1920 and 0 < v < 1080
        return u, v

    def row(self, x, r, z):
        pose = dict(x=x, r=r, z=z)
        return dict(pose, centres=[self.pixel(q, pose) for q in self.rings])

    def rows(self):
        return dict(P0=self.row(0, 90., 150.), PZ=self.row(0, 90., 105.25),
                    PL=self.row(0, 80.2, 150.), PR=self.row(0, 100.24, 150.),
                    PX=self.row(24.85, 90., 150.))


def replay(sign, on_x, noise=.08, seed=29):
    rng = random.Random(seed)
    cam = Camera(sign, on_x)
    rows = cam.rows()
    def jitter(p):
        return [v+rng.uniform(-noise, noise) for v in p]
    for row in rows.values():
        row["centres"] = [jitter(q) for q in row["centres"]]
    scan = fit_ring_motion_scan(rows)
    assert scan["cam_on_x"] is on_x and scan["s_r"] == sign
    assert abs(scan["H_cam_mm"]-375.) < 2.
    assert abs(scan["ppm"]-2.48) < .002
    assert scan["rot_rms_mm"] < .2
    xg, rg = 25.19, 89.77
    jaw = cam.jaw(xg, rg)
    top = jitter(cam.pixel(jaw, rows["P0"], 60.07))
    parallax = math.dist(top, cam.pixel(jaw, rows["P0"]))/2.48
    assert parallax > 7.
    model = solve_from_scan_and_drop(scan, top, xg, rg, 60.07)
    def targets(fit):
        out = []
        for q, uv in zip(cam.rings, scan["ring_centers_px"]):
            x, r = fit.inverse(*uv)
            delta = math.dist(cam.jaw(x, r), q)
            assert 0. <= x <= 77.4 and 0 < r < 180. and delta < 1., (q, x, r, delta)
            out.append(dict(x_mm=x, r_deg=r, error_mm=delta))
        return out
    bindings = {}
    for i, (x,y) in enumerate(cam.rings, 1):
        fit = solve_from_scan_and_ring(scan, i, math.hypot(x, y)-180.,
                                       90.+sign*math.degrees(math.atan2(x, -y)))
        bindings[str(i)] = targets(fit)
    return dict(scan=scan, hand_eye=asdict(model), raw_parallax_mm=parallax,
                single_drop=targets(model), bind_ring=bindings)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("on_x", [True, False])
@pytest.mark.parametrize("seed", range(16))
def test_3d(sign, on_x, seed):
    case = replay(sign, on_x, seed=seed)
    assert abs(case["hand_eye"]["L0_mm"]-180.) < .5


def setup_bench(tmp_path):
    b = Bench(tmp_path)
    b.p.place_view.x, b.p.place_view.r, b.p.place_view.z = 0., 90., 150.
    b.p.work_z.update(ground_layer1_z=6.01, ground_layer2_z=66.08)
    b.p.limits["x"]["max_limit"] = 88.
    return b


def pos(b):
    return {k: b.axes[str(i)]["pos"] for i, k in enumerate("zxr")}


@pytest.mark.parametrize("color", [0, 4])
@pytest.mark.parametrize("px", [True, False])
def test_motion(tmp_path, color, px):
    b = setup_bench(tmp_path)
    cam = Camera(-1, True)
    modes, events = [], []
    if not px:
        b.p.limits["x"]["max_limit"] = 19.
    def observe():
        pose = pos(b)
        assert modes[-1] == "ring_station" and pose["z"] >= 100.
        b.advance(.01)
        row = cam.row(**pose)
        row["centres"].reverse()
        events.append(pose)
        return dict(row, captured=b.time, detected=True, stable=True, partial=False)
    scan = scan_rings(b.arm, observe, modes.append, lambda *_: None)
    assert modes == ["ring_station"]*(4+int(px))+["idle"]
    expected = [(0, 90, 150), (0, 90, 105), (0, 80, 150), (0, 100, 150)]
    if px:
        expected.append((25, 90, 150))
    assert [tuple(e[k] for k in "xrz") for e in events] == [t for t in expected for _ in range(3)]
    assert all(v >= 10000 for op, axis, v in b.calls if op == 2 and axis == 0)
    assert [a for op,a,_ in b.calls if op == 20] == [2]
    assert pos(b) == scan["view_pose"] == dict(x=0., r=90., z=150.)
    assert scan["cam_on_x"] is (True if px else None)
    b.calls.clear()
    b.p.limits["x"]["max_limit"] = 88.
    count = []
    def material():
        assert modes[-1] == "material_pickup" and pos(b) == scan["view_pose"]
        b.advance(.012)
        u,v = cam.pixel(cam.jaw(25.,90.), pos(b), 28.)
        count.append(True)
        return [dict(color_id=i, center_x=a, center_y=t, captured=b.time, stable=True)
                for i,a,t in ((5,225,900),(4,532,600),(3 if not color else 4,u,v)) if not (color and a == 532)]
    result = calibrate_single_drop(b.arm, scan, color, material, modes.append, lambda *_: None)
    assert len(count) == 5 and modes[-2:] == ["material_pickup", "idle"]
    assert result.L0_mm == pytest.approx(180.)
    assert [a for op,a,_ in b.calls if op == 20] == [2]
    assert [v for op,a,v in b.calls if op == 2 and a == 0 and v < 10000] == [601]
    assert [v for op,a,v in b.calls if op == 2 and a == 1] == [2500, 0]
    assert pos(b) == scan["view_pose"]


@pytest.mark.parametrize("reason", ["low", "angle", "zoom", "height", "rot", "rms", "x", "nan", "scale"])
def test_bad_fit(reason):
    cam = Camera(1, False)
    rows = cam.rows()
    if reason == "low":
        rows["PZ"]["z"] = 126.
    elif reason == "angle":
        rows["PL"]["r"] = 75.
    elif reason == "zoom":
        rows["PZ"]["centres"] = rows["P0"]["centres"]
    elif reason == "height":
        rows["PZ"]["z"] = 15.
    elif reason == "rot":
        rows["PL"]["centres"] = rows["PR"]["centres"]
    elif reason == "nan":
        rows["P0"]["r"] = float("nan")
    elif reason == "scale":
        rows["PZ"] = cam.row(0., 94., 105.)
    else:
        key = "PR" if reason == "rms" else "PX"
        rows[key]["centres"] = [(u+32., v) for u, v in rows[key]["centres"]]
    with pytest.raises(ValueError):
        fit_ring_motion_scan(rows)


@pytest.mark.parametrize("failure", ["stale", "duplicate", "partial", "unstable", "stacked",
                                    "missing", "jitter", "moved", "unseen", "reset"])
def test_bad_exposures(tmp_path, failure):
    cam = Camera(1, True)
    b = setup_bench(tmp_path)
    first, modes = [], []
    def mode(name):
        modes.append(name)
        if failure == "reset" and name == "ring_station":
            raise RuntimeError("reset")
    def read():
        b.advance(.01)
        first.append(b.time)
        row = cam.row(**pos(b))
        if failure == "moved":
            b.axes["2"]["pos"] += 1.
        if failure == "missing":
            row["centres"].pop()
        if failure == "jitter" and len(first)%2:
            row["centres"] = [(u, v+8.) for u,v in row["centres"]]
        stamp = first[0] if failure == "duplicate" else b.time-int(failure == "stale")
        return dict(row, captured=stamp, detected=failure != "unseen", partial=failure == "partial",
                    layer="stacking" if failure == "stacked" else "rings", stable=failure != "unstable")
    with pytest.raises(RuntimeError):
        scan_rings(b.arm, read, mode, lambda *_: None)
    assert modes == ["ring_station", "idle"]


def test_no_motion_and_bounds(tmp_path):
    b = setup_bench(tmp_path)
    scan = fit_ring_motion_scan(Camera(1, False).rows())
    for k in "xrz":
        changed = scan["view_pose"].copy()
        changed[k] += .1
        with pytest.raises(ValueError):
            calibrate_single_drop(b.arm, dict(scan, view_pose=changed), 1, None, None, None)
    for key,val in (("ppm", -1), ("s_r", 0), ("rot_rms_mm", 2.5001), ("u_O", math.inf)):
        with pytest.raises(ValueError):
            validate_scan(dict(scan, **{key:val}))
    for i in (0, 4, 1.5, True):
        with pytest.raises(ValueError):
            solve_from_scan_and_ring(scan, i, 25., 90.)
    b.p.place_view.z = 129.
    with pytest.raises(ValueError):
        scan_rings(b.arm, None, None, None)
    b.p.place_view.z, b.p.place_view.r = 150., b.p.limits["r"]["max_limit"]-10.
    with pytest.raises(ValueError):
        scan_rings(b.arm, None, None, None)
    assert not b.calls
    active = HandEye(700, 1100, 600., 2.5, 1., 1, 150., 3.5)
    for patch in (dict(L0_mm=49.99), dict(L0_mm=600.01), dict(rms_mm=3.51)):
        with pytest.raises(ValueError):
            HandEye(**(asdict(active) | patch))


@pytest.mark.parametrize("h", [5., 72., 125.])
def test_height_fallback_and_measured_release(tmp_path, h):
    b = setup_bench(tmp_path)
    b.p.work_z.pop("ground_layer2_z")
    b.p.height_model.material_height_mm = h
    b.p.material_centroid_mm = .45*max(20.,min(h,120.))
    cam = Camera(1, False)
    scan = fit_ring_motion_scan(cam.rows())
    move_z = b.arm.move_z
    def bias(v):
        move_z(v)
        if v == 6.01:
            b.axes["1"]["pos"], b.axes["2"]["pos"] = 25.24, 90.36
    b.arm.move_z = bias
    def read():
        b.advance(.01)
        u,v = cam.pixel(cam.jaw(25.24,90.36), pos(b), .45*max(20.,min(h,120.)))
        return [dict(color_id=2, center_x=u, center_y=v, stable=True, captured=b.time)]
    model = calibrate_single_drop(b.arm, scan, 0, read, lambda _: None, lambda *_: None)
    assert model.L0_mm == pytest.approx(180.)
    assert model.inverse(*scan["ring_centers_px"][1]) == pytest.approx((22.,90.))


@pytest.mark.parametrize("ids", [(4,5), (5,), (1,3), (1,1)])
def test_no_second_grip_on_ambiguity(tmp_path, ids):
    b = setup_bench(tmp_path)
    modes = []
    scan = fit_ring_motion_scan(Camera(1, False).rows())
    def read():
        b.advance(.01)
        return [dict(color_id=i,center_x=900,center_y=540,captured=b.time,stable=True) for i in ids]
    with pytest.raises(RuntimeError, match="五帧"):
        calibrate_single_drop(b.arm, scan, 0, read, modes.append, lambda *_: None)
    assert [a for op,a,_ in b.calls if op == 20] == [2]
    assert modes == ["material_pickup","idle"]


def test_motor_fault_stops_before_idle_rpc(tmp_path):
    b = setup_bench(tmp_path)
    events = []
    def fault(x,r,z):
        b.arm._cmd(2, 1, 100)
        raise RuntimeError("MOTOR")
    def mode(name):
        events.append(name)
        assert (3,1,0) in b.calls
    b.arm.move_xr = fault
    with pytest.raises(RuntimeError, match="MOTOR"):
        scan_rings(b.arm, None, mode, lambda *_: None)
    assert events == ["idle"]
    assert b.calls.count((3,1,0)) == 1
