"""Full command dispatch and saved camera geometry without ROS or hardware."""
import math
import time
from types import SimpleNamespace as NS

import pytest
from r1_mission import workcell_config as wc
from r1_mission.hand_eye import fit_ring_motion_scan
from r1_mission.arm_executor import ArmWorkcellExecutor
from r1_ui import bridge_node as ui
from r1_vision.vision_mode import normalize_vision_mode
from test_servo_tray import rig
from test_workcell_pick import cell, http


def prepare(c):
    wc.update_file(c.p, dict(place_view=dict(x=0., r=90.), ground_layer1_z=6.01, ground_layer2_z=66.08))
    c.refresh()


def image(x=0., r=90., z=83.):
    a = math.radians(r-90.)
    scale = 937.5/(375.+z-83.)
    return dict(x=x, r=r, z=z, centres=[
        [960.+scale*(math.cos(a)*q-202.*math.sin(a)),
         540.+scale*(165.+x-math.sin(a)*q-202.*math.cos(a))]
        for q in [-150.,0.,150.]])


def prior(c):
    prepare(c)
    scan = fit_ring_motion_scan(image(),image(z=55.),image(r=80.),image(r=100.))
    wc.update_file(c.p, dict(hand_eye_scan=scan))
    return scan


def test_eyes_over_http(cell, monkeypatch):
    c, n = cell, cell.n
    prepare(c)
    files = [c.c,*c.store.paths.values()]
    static = [file.read_bytes() for file in files]
    modes, records, materials = [], [], []
    monkeypatch.setattr(ui, "SetVisionMode", NS(Request=NS))
    n.vision_mode_client = object()
    svc = n._call_service
    def service(client, req, **kw):
        if client is not n.vision_mode_client:
            return svc(client, req, **kw)
        modes.append((req.mode, req.reset_history))
        return NS(success=True,active_mode=normalize_vision_mode(req.mode),message="ok")
    n._call_service = service
    def rings():
        if n.vision_mode != "ring_station":
            return {}
        c.refresh()
        pose = tuple(c.axes[k]["pos"] for k in "120")
        records.append(pose)
        return dict(image(*pose),detected=True,partial=False,stable=True,layer="rings",captured=time.monotonic())
    n._read_hand_rings = rings
    def read():
        if n.vision_mode != "material_pickup":
            return []
        c.refresh()
        assert tuple(c.axes[k]["pos"] for k in "120") == (0.,90.,83.)
        materials.append(True)
        stamp = time.monotonic()
        return [dict(color_id=i, captured=stamp, center_x=960., center_y=v,stable=True)
                for i,v in [(5,945.),(3,540.-937.5*40./(375.-60.07))]]
    n._pick_materials = read
    scan = c.post("hand_eye", "scan_rings")["hand_eye_scan"]
    assert records[::3] == [(0.,90.,83.), (0.,90.,55.), (0.,80.,83.), (0.,100.,83.), (25.,90.,83.)]
    assert modes == [("ring_station",True)]*5+[("idle",False)]
    assert scan["H_cam_mm"] == pytest.approx(375.)
    assert c.post("readiness")["hand_eye_scan"] == wc.read_doc(c.p)["hand_eye_scan"] == scan
    assert not wc.read_doc(c.p).get("hand_eye")
    c.calls.clear()
    reply = c.post("hand_eye", "single_drop", color=0)
    assert len(materials) == 5 and modes[-2:] == [("material_pickup",True),("idle",False)]
    assert [a for op,a,v in c.calls if op == 20] == [2]
    assert [v for op,a,v in c.calls if op == 2 and not a and v < 5000] == [601]
    assert reply["hand_eye"]["L0_mm"] == pytest.approx(180.)
    assert wc.read_doc(c.p)["hand_eye"] == reply["hand_eye"]
    assert all(k in reply["rings"] for k in "123")
    assert reply["rings"]["2"]["x"] == pytest.approx(22.)
    d = c.post("readiness")
    assert d["lamps"]["hand_eye"] and d["solutions"]["1"] == reply["rings"]
    assert [file.read_bytes() for file in files] == static
    assert wc.read_doc(c.p)["vendor"] == [2,3]
    assert n._pose_owner is None and not n._mission_command_lock.locked()
    # Confirm 04 resolves the same saved P0 after idle. Stop the simulation
    # at the motion boundary so that no tray state needs to be invented.
    trial = []
    def capture(arm, x, r, safe_z, work_z):
        assert safe_z >= arm.poses.limits["z"]["safe"]
        trial.append((x,r,work_z()))
    monkeypatch.setattr(ArmWorkcellExecutor,"tray_action",lambda *a: None)
    monkeypatch.setattr(ArmWorkcellExecutor,"_place_at_coords",capture)
    monkeypatch.setattr(ArmWorkcellExecutor,"_pick_at_coords",capture)
    for action in ("test_place","test_pick"):
        c.post("ring_slot",action, ring_id=2, stacked=False, tray_idx=0)
    assert len(trial)==2 and all(row == pytest.approx((22.,90.,6.01)) for row in trial)


@pytest.mark.parametrize("idx", [1,2,3])
def test_bind_no_motion_or_service(cell, idx):
    c = cell
    scan = prior(c)
    q = (idx-2)*150.
    c.axes["1"]["pos"] = math.hypot(q,-202.)-180.
    c.axes["2"]["pos"] = 90.+math.degrees(math.atan2(q,202.))
    c.n._call_service = lambda *a, **kw: pytest.fail("side effect in B2")
    reply = c.post("hand_eye","bind_ring", **({} if idx == 2 else dict(ring_id=idx)))
    assert not c.calls and reply["hand_eye"]["L0_mm"] == pytest.approx(180.)
    assert wc.read_doc(c.p)["hand_eye_scan"] == scan
    assert reply["rings"]["2"]["r"] == pytest.approx(90.)
    assert c.post("readiness")["solutions"]["1"] == reply["rings"]
    # A new scan must not replace the P0 for the working model before B.
    wc.update_file(c.p, dict(hand_eye_scan=dict(ring_centers_px=[[u,v+20.] for u,v in scan["ring_centers_px"]])))
    assert c.post("readiness")["solutions"]["1"] == reply["rings"]
    wc.update_file(c.p, dict(place_view=dict(r=89.)))
    info = c.post("readiness")
    assert not info["lamps"]["hand_eye"] and not info["hand_eye_scan"]


@pytest.mark.parametrize("reason", ["wrong_view","motor","stale","moving","invalid_id","no_scan","timeout","bad_model"])
def test_no_write_on_failed_binding(cell, reason):
    c = cell
    prior(c)
    if reason == "wrong_view":
        wc.update_file(c.p, dict(place_view=dict(x=2.)))
    if reason == "no_scan":
        wc.update_file(c.p, dict(hand_eye_scan=None))
    if reason == "bad_model":
        c.axes["1"]["pos"] = 78.
    if reason in ("motor","timeout"):
        c.axes["0"].update(state_name="FAULT",fault=1 if reason=="timeout" else 2)
    if reason == "moving":
        c.axes["1"].update(moving=True)
    saved = c.p.read_bytes()
    for action in (("single_drop","bind_ring") if reason in ("wrong_view","no_scan") else ("bind_ring",)):
        c.refresh()
        if reason == "stale":
            c.axes["2"]["rx_mono"] -= 10.
        status, reply = http(c.n,"hand_eye",action,ring_id=0 if reason=="invalid_id" else 2)
        assert status in (400,409) and not reply["ok"], reply
        assert c.p.read_bytes() == saved and not c.calls


@pytest.mark.parametrize("abort", ["stop","wrong_mode","concurrent","idle"])
def test_cancel_scan_or_write(cell, abort):
    c, n = cell, cell.n
    prior(c)
    saved = c.p.read_bytes()
    modes = []
    def mode(body):
        name = body["mode"]
        modes.append(name)
        if name == "idle" and abort == "concurrent":
            wc.update_file(c.p, dict(vendor=[4]))
        bad = abort == "wrong_mode" and name != "idle" or abort == "idle" and name == "idle"
        return dict(ok=True, active_mode="qr" if bad else name)
    def read():
        c.refresh()
        if abort == "stop":
            assert http(n,"hand_eye","stop")[0] == 200
        return dict(image(*(c.axes[k]["pos"] for k in "120")),
                    detected=True, partial=False, stable=True, captured=time.monotonic())
    n.set_vision_mode, n._read_hand_rings = mode, read
    status,reply = http(n, "hand_eye","scan_rings")
    assert status == 409 and not reply["ok"], reply
    assert modes[-1] == "idle" and n._pose_owner is None
    if abort == "concurrent":
        doc = wc.read_doc(c.p)
        assert doc["vendor"] == [4] and "hand_eye" not in doc and doc["hand_eye_scan"]["cam_on_x"] is None
    else:
        assert saved == c.p.read_bytes()
