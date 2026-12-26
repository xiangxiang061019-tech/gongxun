"""Exercise HTTP handlers with local fixtures, no ROS transport or live config."""
import cmath
from dataclasses import asdict
import math
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission import station_runtime, workcell_config as wc
from r1_mission.arm_executor import load_workcell_poses
from r1_mission.below_grab import BelowGrabConfig
from r1_mission.hand_eye import fit_ring_motion_scan, solve_from_scan_and_drop
from r1_mission.station_nudge import MotionError
from test_servo_tray import rig
from test_workcell_pick import cell, http

VIEW = dict(z=100., x=20., r=90.)
BASE = dict(z=150., x=0., r=90.)
H, F = 373.62, 373.62*2.835
E = cmath.rect(1., math.radians(-77.06))


def frame(z=150., x=0., r=90.):
    rings = []
    for y in (-150., 0., 150.):
        dx = (199.+1j*y)*cmath.rect(1., math.radians(90.-r)) - (200.+x)
        uv = 960.+540j + F/(H+z-150.)*E*dx
        rings.append([uv.real, uv.imag])
    return dict(z=z, x=x, r=r, centres=rings)


def target(x=35., r=97.):
    d = cmath.rect(180.+x, math.radians(r-90.)) - 220.
    uv = 960.+540j + F/229.44*E*d
    return dict(center_x=uv.real, center_y=uv.imag, color_id=1, stable=True)


def at_view(c, view=VIEW):
    for i, k in enumerate("zxr"):
        c.axes[str(i)].update(pos=view[k], target=view[k])
    c.refresh()


def setup_cell(c, *, old=True):
    c.n._saved_arm_cal["0"]["max_limit"] = 150.
    wc.update_file(c.c, dict(arm_limits=c.n._saved_arm_cal))
    wc.update_file(c.p, dict(place_view=BASE, turntable_view=VIEW,
                   ground_layer1_z=6.01, ground_layer2_z=66.08, tray_work_z=115.,
                   below_grab=dict(uv_saved=False, grab_z_mm=40.12, still_dwell_s=.05, wait_timeout_s=.28)))
    for layer in ("rings", "stacking", "turntable"):
        disk = layer == "turntable"
        c.store.reference(layer, VIEW if disk else BASE,
                          [[960., 330.]] if disk else frame()["centres"], radius=405.)
        matrix = dict(turntable=dict(image_to_body_mm=[[.4, 0.], [0., -.4]])) if disk else dict(
            correction_calibration=dict(chassis_image_to_motion=[[1,0,0],[0,1,0],[0,0,-1]]))
        wc.update_file(c.store.paths[layer], dict(matrix, micro_calibration=dict(complete=True)))
    if old:
        scan = fit_ring_motion_scan(frame(), frame(z=105.), frame(r=80.), frame(r=100.), frame(x=25.))
        scan.pop("x_shift_dir")
        uv = 960.+540j + F/(H-60.07)*E*5.
        model = solve_from_scan_and_drop(scan, [uv.real, uv.imag], 25., 90., 60.07)
        wc.update_file(c.p, dict(hand_eye_scan=scan, hand_eye=asdict(model),
                       hand_eye_reference=dict(view_pose=BASE, ring_centers_px=scan["ring_centers_px"])))
    c.n.materials = [target()]
    c.modes, c.stamps = [], []
    c.n.vision_mode = "idle"
    def mode(body):
        name = body["mode"]
        c.modes.append((name, body["reset_history"]))
        c.n.vision_mode = name
        if body["reset_history"]:
            c.n.turntable_state = None
        return dict(ok=True, active_mode=name)
    c.n.set_vision_mode = mode
    at_view(c)
    return c


def fresh_stream(c):
    def read():
        assert c.n.vision_mode == "material_pickup"
        assert not c.calls
        c.refresh()
        c.stamps.append(time.monotonic())
        return [dict(m, captured=c.stamps[-1]) for m in c.n.materials]
    c.n._pick_materials = read


def live(c, *, y=300., radius=410., age=0., detected=True):
    c.n.turntable_state = dict(center_x_px=960., center_y_px=y, radius_px=radius, detected=detected)
    c.n.turntable_received_at = time.monotonic()-age


def contest_node(c):
    return NS(enable_visual_align=True, _ops_corrector=NS(cfg=NS(enabled=True, correct_yaw=True)),
              publish_map_to_odom=True, _station_store=c.store, mission=NS(checkpoints=[]))


def test_existing_site_no_teach_or_rewrite_and_preflight(cell, monkeypatch):
    c = setup_cell(cell)
    monkeypatch.setattr(BelowGrabConfig, "solve", lambda *a: pytest.fail("legacy solver"))
    files = [c.p, c.c, *c.store.paths.values()]
    before = [f.read_bytes() for f in files]
    doc = c.post("readiness")
    assert doc["ready"] and len(doc["lamps"]) == 5 and all(doc["lamps"].values()), doc["errors"]
    assert doc["checks"]["below_grab"] and not doc["below_grab"]["uv_saved"]
    assert "x_shift_dir" not in doc["hand_eye_scan"]
    pv = doc["preview"]
    assert pv["ok"] and pv["mode"] == "3d_hand_eye" and pv["circle_source"] == "station"
    assert pv["ppm_top"] == pytest.approx(4.62, abs=.005)
    assert pv["d_top_mm"] == pytest.approx(229.44)
    assert (pv["x_mm"], pv["r_deg"]) == (35., 97.)
    poses = load_workcell_poses(c.p, calibration_path=c.c)
    node = contest_node(c)
    station_runtime.preflight(node, poses)
    poses.hand_eye_scan["cam_on_x"] = None
    poses.below_grab.uv_saved = True
    with pytest.raises(MotionError, match="X 行程未测"):
        station_runtime.preflight(node, poses)
    poses.work_z.pop("tray_work_z")
    with pytest.raises(MotionError, match="四个工作 Z"):
        station_runtime.preflight(node, poses)
    c.n.vision_mode = "material_pickup"
    c.post("below_grab", "dry_run", color=1, tray_idx=1)
    assert c.calls == [(2,0,14000), (2,1,3500), (2,2,9700)]
    assert not c.modes and [f.read_bytes() for f in files] == before


@pytest.mark.parametrize("action", ["dry_run", "pick_to_tray"])
def test_idle_to_pickup_to_idle(cell, action):
    c = setup_cell(cell)
    live(c)
    fresh_stream(c)
    c.post("below_grab", action, color=1, tray_idx=1)
    assert c.modes == [("material_pickup", True), ("idle", False)]
    assert len(c.stamps) >= 2 and c.stamps[-1]-c.stamps[0] >= .05
    assert (2,1,3500) in c.calls and (2,2,9700) in c.calls
    if action == "dry_run":
        assert c.calls == [(2,0,14000), (2,1,3500), (2,2,9700)]
    else:
        assert c.calls.index((2,0,4012)) < c.calls.index((20,0,0)) < c.calls.index((28,2,1600))
        assert (2,0,11500) in c.calls
        assert [c.axes[str(i)]["pos"] for i in range(3)] == [100.,20.,90.]


def test_02_full_scan_drop_then_03(cell):
    c = setup_cell(cell, old=False)
    def rings():
        c.refresh()
        if c.n.vision_mode != "ring_station":
            return {}
        pose = [c.axes[str(i)]["pos"] for i in range(3)]
        return dict(frame(*pose), detected=True, stable=True, captured=time.monotonic())
    c.n._read_hand_rings = rings
    scan = c.post("hand_eye", "scan_rings")["hand_eye_scan"]
    assert scan["x_shift_dir"] == pytest.approx((-E.real, -E.imag))
    original = c.n._pick_materials
    def material():
        c.refresh()
        # material_pickup reports the silhouette centroid, not the top face.
        uv = 960.+540j + F/(H-28.)*E*5.
        return [dict(target(), center_x=uv.real, center_y=uv.imag, captured=time.monotonic())]
    c.n._pick_materials = material
    model = c.post("hand_eye", "single_drop", color=1)["hand_eye"]
    assert model["L0_mm"] == pytest.approx(180.)
    c.n._pick_materials = original
    at_view(c)
    c.calls.clear()
    assert c.post("readiness")["ready"]
    fresh_stream(c)
    c.post("below_grab", "dry_run", color=1, tray_idx=1)
    assert c.calls == [(2,0,14000), (2,1,3500), (2,2,9700)]


@pytest.mark.parametrize("bad", ["above", "radius", "outside", "wrong_pose", "drift",
                                 "stale", "wrong_mode", "no_z1", "mismatch", "unknown"])
def test_rejections_no_wire_commands(cell, bad):
    c = setup_cell(cell)
    if bad == "wrong_pose": c.axes["2"]["pos"] += .46
    if bad == "above": live(c, y=610.)
    if bad == "radius": live(c, radius=57.)
    if bad == "outside": c.n.materials[0]["center_x"] = 1400.
    if bad == "no_z1": wc.update_file(c.p, dict(below_grab=dict(grab_z_saved=False)))
    if bad == "mismatch": wc.update_file(c.p, dict(hand_eye_scan=dict(s_r=-1)))
    if bad == "unknown": wc.update_file(c.p, dict(hand_eye_scan=dict(cam_on_x=None)))
    if bad == "wrong_mode":
        def reject(body):
            c.modes.append(body["mode"])
            return dict(ok=True, mode="idle")
        c.n.set_vision_mode = reject
    elif bad == "drift":
        def moved():
            c.axes["1"]["pos"] += .9
            return [dict(target(), captured=time.monotonic())]
        c.n._pick_materials = moved
    elif bad == "stale":
        c.n.materials_captured_at = time.monotonic()-1.
    else:
        c.n.vision_mode = "material_pickup"
        c.n.materials_captured_at = time.monotonic()
    c.refresh()
    status, data = http(c.n, "below_grab", "dry_run", color=1, tray_idx=0)
    assert status >= 400 and not data["ok"] and not c.calls, data
    if bad in ("stale", "drift"): assert c.modes[-1] == ("idle",False)
    if bad == "wrong_mode": assert c.modes == ["material_pickup", "idle"]
    if bad in ("mismatch", "unknown", "no_z1"):
        doc = c.post("readiness")
        assert not doc["checks"]["below_grab"] and doc["preview"]["mode"] == "invalid"
        status, _ = http(c.n, "below_grab", "pick_to_tray", color=1, tray_idx=0)
        assert status >= 400 and not c.calls


def test_live_circle_fallback_and_unaligned_trial(cell):
    c = setup_cell(cell)
    for params in (dict(age=.61), dict(detected=False), dict(radius=20.), dict(radius=math.nan)):
        live(c, y=600., **params)
        pv = c.post("readiness")["preview"]
        assert pv["ok"] and pv["circle_source"] == "station"
    live(c, y=600.)
    assert not c.post("readiness")["preview"]["ok"]
    c.axes["1"]["pos"] = 18.
    assert c.post("readiness")["preview"]["circle_source"] == "station"
    at_view(c)
    wc.update_file(c.store.paths["turntable"], dict(turntable=dict(image_to_body_mm=None)))
    live(c)
    doc = c.post("readiness")
    assert not doc["ready"] and not doc["lamps"]["turntable"]
    assert doc["preview"]["circle_source"] == "live" and doc["preview"]["ok"]
    fresh_stream(c)
    c.post("below_grab", "dry_run", color=1, tray_idx=0)
    assert (2,2,9700) in c.calls


def test_tuning_writes_only_allowed_config(cell):
    c = setup_cell(cell)
    before = wc.read_doc(c.p)
    for bad in (dict(offset_x_mm=15.01), dict(offset_r_deg=-5.01), dict(offset_r_deg=True)):
        assert http(c.n, "below_grab", "save_config", values=bad)[0] == 400
    assert wc.read_doc(c.p) == before
    c.post("below_grab", "save_config", values=dict(offset_x_mm=1.25, offset_r_deg=-.4))
    pv = c.post("readiness")["preview"]
    assert (pv["x_mm"], pv["r_deg"]) == (36.25, 96.6)
    after = wc.read_doc(c.p)
    assert all(after[k] == v for k,v in before.items() if k != "below_grab")
    assert not after["below_grab"]["uv_saved"] and not c.calls


@pytest.mark.parametrize("saved_z,view_z,d_top", [(None, 140., 269.44), (100., 100., 229.44)])
def test_live_trial_before_any_turntable_station_reference(cell, saved_z, view_z, d_top):
    c = setup_cell(cell)
    # Same 3D solver at the automatic fallback and the explicit observation Z.
    c.store.paths["turntable"].rename(c.p.parent/"held-station.json")
    wc.update_file(c.p, dict(turntable_view=dict(z=saved_z)))
    at_view(c, dict(VIEW, z=view_z))
    live(c)
    pv = c.post("readiness")["preview"]
    assert pv["mode"] == "3d_hand_eye" and pv["d_top_mm"] == pytest.approx(d_top)
    assert pv["ok"] and pv["circle_source"] == "live"
    fresh_stream(c)
    c.post("below_grab", "dry_run", color=1, tray_idx=0)
    lift = [(2,0,14000)] if view_z < 140. else []
    assert c.calls == lift + [(2,1,round(100*pv["x_mm"])), (2,2,round(100*pv["r_deg"]))]


def test_preexisting_pickup_real_pick_still_needs_distinct_still_frames(cell):
    c = setup_cell(cell)
    c.n.vision_mode = "material_pickup"
    stamp = time.monotonic()
    c.n._pick_materials = lambda: [dict(target(), captured=stamp)]
    code, reply = http(c.n, "below_grab", "pick_to_tray", color=1, tray_idx=1)
    assert code >= 400 and "超时" in reply["error"] and not c.calls and not c.modes


def test_legacy_real_pick_still_needs_z1(cell):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    at_view(c, c.doc["turntable_view"])
    code, reply = http(c.n, "below_grab", "pick_to_tray", color=1, tray_idx=1)
    assert code >= 400 and "Z1" in reply["error"] and not c.calls
