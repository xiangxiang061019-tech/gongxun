"""Layer 89. Independent forward camera model, truth and negative controls."""
import json
import math
import random
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from r1_mission.camera_ops_extrinsic import (
    KEY, MODE, Extrinsic, Fix, active, ground_pixels, register, solve_extrinsic, status,
)
from r1_mission.camera_station import save_camera
from r1_mission.drive_plan import Pose, distance, wrap
from r1_mission.ops_calibration import OpsDriftCorrector
from r1_mission.ring_assist import transformed_uv
from r1_mission.station_calibration import FIXED
from r1_mission.station_nudge import body_target
from r1_mission.workcell_config import update_file
from r1_mission.workcell_geometry import calibration_warnings
from test_ring_assist88 import station

VIEW = dict(z=125., x=0., r=90.)
CENTER = (939.8, 527.3)
MAP = dict(ROUGH=[(75., 1050.+i*150.) for i in range(3)],
           STORAGE=[(1050.+i*150., 2325.) for i in range(3)])


class Lens:
    """Does not use firmware inverse transforms, station references, or estimated poses."""
    def __init__(self, angle=7.5, su=-1, sv=1, ppm=2.5):
        self.angle, self.su, self.sv, self.ppm = angle, su, sv, ppm
        self.c, self.s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        self.origin = (967.4, 540.+sv*235.*ppm)
        self.arm = self.pixel(55., -35.)
        self.scan = dict(cx=CENTER[0], cy=CENTER[1], ppm=ppm, view_pose=VIEW.copy())

    def pixel(self, f, l):
        return (self.origin[0]+self.su*self.ppm*(self.c*f+self.s*l),
                self.origin[1]+self.sv*self.ppm*(-self.s*f+self.c*l))

    def observe(self, stage, p, scale=1.):
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        points = []
        for x, y in MAP[stage.split("_")[0]]:
            dx, dy = x-p.x*1000., y-p.y*1000.
            q = self.pixel(c*dx+s*dy, -s*dx+c*dy)
            points.append(tuple(a+scale*(b-a) for a, b in zip(CENTER, q)))
        return tuple(points)

    def fixes(self, stage="ROUGH_1", seed=None, yaw=9., away=35.):
        rng = random.Random(seed)
        p0 = body_target(station(stage), 0., away, yaw)
        out = []
        for step in [(0.,0.,0.), (39.71,.24,.29), (.62,-.81,7.85), (-.7,.36,-8.24)]:
            p = body_target(p0, *step)
            obs = self.observe(stage, p)
            if seed is not None:
                p = body_target(p, rng.uniform(-.012,.012), rng.uniform(-.012,.012),
                                rng.uniform(-.002,.002))
                obs = tuple(tuple(q+rng.uniform(-.025,.025) for q in pt) for pt in obs)
            out.append(Fix(p, obs))
        return out

    def fit(self):
        return solve_extrinsic(self.fixes(), VIEW)


@pytest.mark.parametrize("angle", [7.5, -12.])
@pytest.mark.parametrize("su,sv", [(-1,1), (-1,-1), (1,1), (1,-1)])
@pytest.mark.parametrize("seed", [1, 8, 20261223, 89])
@pytest.mark.parametrize("stage", ["ROUGH_1", "STORAGE_1"])
def test_measure_pose_pairs_and_handedness(tmp_path, stage, angle, su, sv, seed):
    lens = Lens(angle, su, sv)
    fixes = lens.fixes(stage, seed)
    ext = solve_extrinsic([Fix(f.pose, tuple(sorted(f.pixels))) for f in fixes], VIEW, image_order=True)
    error = math.dist((ext.u_ops, ext.v_ops), lens.origin)/lens.ppm
    assert error < .5 and abs(ext.theta_cam_deg-angle) < .1
    assert ext.rms_mm <= 1.5 and ext.max_mm <= 2.5 and ext.angle_residual_deg <= .35
    path = tmp_path/"workcell_poses.json"
    before = update_file(path, {"place_view":dict(VIEW, stack_z=144.), "hand_eye_scan":lens.scan,
                               "hand_eye":dict(u_O=lens.arm[0], v_O=lens.arm[1]), "vendor":{"keep":42}})
    saved = save_camera(path, before, ext)
    assert saved["handedness"] == su*sv
    assert math.dist(saved["arm_offset_body_mm"], (55., -35.)) < .5
    data = json.loads(path.read_bytes())
    assert data["vendor"]["keep"] == 42 and data["place_view"]["stack_z"] == 144.
    assert active(data).ppm == ext.ppm and data[MODE] == "direct"
    assert status(data)["enabled"] and status(data)["calibrated"]


@pytest.mark.parametrize("bad", ["small_turn", "reverse", "wrong_order", "angle", "span",
                                 "outlier", "yaw", "middle", "nonfinite", "collapsed", "missing"])
def test_no_bad_solve_or_overwrite(tmp_path, bad):
    lens = Lens(27. if bad == "angle" else -5.)
    fixes = lens.fixes()
    path = tmp_path/"workcell_poses.json"
    old = update_file(path, {"place_view":VIEW, KEY:Lens().fit().document()})
    prior = path.read_bytes()
    f = fixes[1]
    if bad == "small_turn":
        fixes[-1] = fixes[0]
    elif bad == "reverse":
        fixes[1] = replace(f, pose=body_target(fixes[0].pose, -40.))
    elif bad == "wrong_order":
        fixes = [replace(k, pixels=k.pixels[::-1]) for k in fixes]
    elif bad == "span":
        fixes[1] = replace(f, pixels=tuple((x*1.06, y*1.06) for x, y in f.pixels))
    elif bad == "outlier":
        fixes[1] = replace(f, pose=body_target(f.pose, 9., 0.))
    elif bad == "yaw":
        fixes[3] = replace(fixes[3], pose=body_target(fixes[3].pose, yaw_deg=1.1))
    elif bad == "middle":
        fixes = [replace(k, pixels=(k.pixels[0], (k.pixels[1][0], k.pixels[1][1]+15.), k.pixels[2])) for k in fixes]
    elif bad == "nonfinite":
        fixes[1] = replace(f, pose=Pose(float("nan"),0.,0.))
    elif bad == "collapsed":
        fixes[1] = replace(f, pixels=(f.pixels[0],)*3)
    elif bad == "missing":
        fixes.pop()
    with pytest.raises(ValueError):
        save_camera(path, old, solve_extrinsic(fixes, VIEW))
    assert prior == path.read_bytes()


@pytest.mark.parametrize("key", "zxr")
def test_exact_binding_atomic_and_explicit_legacy(tmp_path, key):
    path = tmp_path/"workcell_poses.json"
    prior = update_file(path, {"place_view":dict(VIEW,stack_z=127.), KEY:Lens().fit().document()})
    updated = update_file(path, {"place_view":{key:VIEW[key]+.01}})
    with pytest.raises(ValueError, match="重新标定"):
        active(updated)
    assert "重新标定" in calibration_warnings(updated, {})[KEY]
    with pytest.raises(ValueError, match="未覆盖"):
        save_camera(path, prior, Lens(-3.).fit())
    assert json.loads(path.read_bytes()) == updated
    assert active({**updated, MODE:"legacy"}) is None
    assert active({"place_view":VIEW}) is None
    assert active({**prior, "place_view":dict(VIEW, stack_z=139.)})


@pytest.mark.parametrize("key,value", [("max_mm",2.501), ("rms_mm",1.51), ("angle_residual_deg",.351),
    ("u_ops",float("nan")),("v_ops",True), ("ppm",0.), ("rot_2x2",[[.99,.01],[0.,1.]]),
    ("theta_cam_deg",5.),("ring1_side","right"),("handedness",1),("ops_offset_body_mm",[12.,0.])])
def test_persisted_gates(key,value):
    raw = Lens().fit().document()
    raw[key] = value
    with pytest.raises(ValueError):
        Extrinsic.load(raw, VIEW)


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("angle,su,sv", [(7.5,-1,1), (-12.,-1,-1), (-12.,1,-1), (7.5,1,1)])
def test_absolute_truth_not_dock(stage, angle, su, sv):
    lens = Lens(angle,su,sv)
    ext = lens.fit()
    dock = station(stage)
    true = Pose(dock.x+.022, dock.y-.018, wrap(dock.yaw-math.radians(2.8)))
    raw = Pose(true.x+.045, true.y-.030, wrap(true.yaw+math.radians(3.5)))
    stacked = stage == "STORAGE_2"
    pixels = lens.observe(stage, true, 1.43 if stacked else 1.)
    reg = register(ext,stage,sorted(pixels),stacked=stacked,scan=lens.scan,image_order=True)
    assert distance(reg.true_pose,true) < .0005
    assert abs(math.degrees(wrap(reg.true_pose.yaw-true.yaw))) < .05
    samples = [NS(pose=raw, velocity=(0.,)*3, stamp=1.+j*.02) for j in range(6)]
    drift = OpsDriftCorrector()
    drift.reset_identity()
    result = drift.update_from_window(stage,reg.true_pose,samples,aligned=True,now_mono=1.1)
    assert result.accepted
    assert (result.dx_mm,result.dy_mm,result.dyaw_deg) == pytest.approx((-45.,30.,-3.5))
    corrected = drift.odom_to_map(raw)
    assert distance(corrected,true) < 1e-9 and abs(wrap(corrected.yaw-true.yaw)) < 1e-9
    assert distance(corrected,dock) > .028


@pytest.mark.parametrize("ratio", [.75,.97,1.,1.238,1.52,1.85])
@pytest.mark.parametrize("angle", [7.5,-12.])
def test_pinhole_stack_different_z_and_measured_motion(ratio,angle):
    lens = Lens(angle)
    ext = lens.fit()
    stage = "STORAGE_2"
    p = body_target(station(stage),35.,0.,-3.)
    obs = lens.observe(stage,p,ratio)
    fit = register(ext,stage,obs,stacked=True,scan=lens.scan)
    assert max(math.dist(a,b) for a,b in zip(fit.ground,lens.observe(stage,p))) < .01
    assert distance(fit.true_pose,p) < 1.e-9
    delta = (-38.4,1.2,-.43)
    after = lens.observe(stage,body_target(p,*delta))
    poses = NS(place_view=NS(**VIEW,stack_z=139.),camera_ops_extrinsic=ext.document())
    for i,uv in enumerate(fit.ground):
        moved = transformed_uv(poses,stage,i+1,station(stage),uv,delta)
        assert math.dist(moved,after[i]) < .01


@pytest.mark.parametrize("bad", ["tiny","huge","skew","middle","order","scan","stale_scan","span","stretch","raw"])
def test_reject_false_registration(bad):
    lens = Lens()
    ext = lens.fit()
    stage = "STORAGE_2"
    pts = list(lens.observe(stage,station(stage),dict(tiny=.749,huge=1.851,span=1.05,stretch=1.035).get(bad,1.)))
    scan = lens.scan
    if bad == "skew": pts[1] = (pts[1][0],pts[1][1]+26.)
    if bad == "middle": pts[1] = (pts[1][0]+26.,pts[1][1])
    if bad == "scan": scan = {}
    if bad == "stale_scan": scan["view_pose"]["x"] += .01
    if bad == "order": pts.reverse()
    if bad == "raw": stage = "RAW_PICK_2"
    with pytest.raises(ValueError):
        register(ext,stage,pts,stacked=bad not in ("span","stretch","raw"),scan=scan)

@pytest.mark.parametrize("key,value",[("rot_rms_mm",2.51),("H_cam_mm",100.),("ppm",0.),
                                     ("cx",float("inf")),("cy",None),("s_r",0)])
def test_reject_invalid_full_scan_in_stack_and_ui(key,value):
    lens=Lens()
    ext=lens.fit()
    scan=dict(lens.scan,H_cam_mm=350.,rot_rms_mm=.16,s_r=-1,u_O=lens.arm[0],v_O=lens.arm[1],
              ring_centers_px=sorted(lens.observe("STORAGE_1",station("STORAGE_1"))))
    pts=lens.observe("STORAGE_2",station("STORAGE_2"),1.19)
    register(ext,"STORAGE_2",pts,stacked=True,scan=scan)
    scan[key]=value
    assert status({"place_view":VIEW,KEY:ext.document(),"hand_eye_scan":scan})["stack_error"]
    with pytest.raises(ValueError):
        register(ext,"STORAGE_2",pts,stacked=True,scan=scan)


def test_arm_offset_is_invalidated_by_stale_eye_after_camera_recalibration():
    lens=Lens()
    doc={"place_view":VIEW,KEY:lens.fit().document(),
         "hand_eye":dict(u_O=lens.arm[0],v_O=lens.arm[1],calib_view_z_mm=VIEW["z"])}
    assert status(doc)["arm_offset_body_mm"]==pytest.approx((55.,-35.))
    doc["hand_eye_reference"]={"view_pose":dict(VIEW,r=90.01)}
    assert "arm_offset_body_mm" not in status(doc)
