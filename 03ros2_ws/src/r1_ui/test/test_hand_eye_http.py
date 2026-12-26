"""Exercise request dispatch, real command guards, successful commit and abort."""
import math
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from r1_mission.hand_eye import HandEye, sample_plan
from r1_ui import bridge_node as ui
from r1_vision.vision_mode import normalize_vision_mode
from r1_mission import workcell_config as wc
from test_servo_tray import rig
from test_workcell_pick import cell, http


def test_panel():
    root = Path(__file__).resolve().parents[1]/"r1_ui/static"
    page = (root/"index.html").read_text("utf8")
    script = (root/"app.js").read_text("utf8")
    assert '手推标定' not in page+script
    assert "/api/ring_calib/" not in script and "wc-manual" not in page
    assert page.count('data-check=') == 5 and page.count('data-act="teach_z"') == 4
    assert "一键自动手眼标定" in page and "1000–1800" in page
    assert "teach_layer1" not in page + script and "coarse_move" not in script


@pytest.mark.parametrize("abort", [False, True])
def test_real_http_lease_save_cancel(cell, abort, monkeypatch):
    c = cell
    n = c.n
    for key,z in (("turntable_grab_z",40.12), ("ground_layer1_z",20.), ("ground_layer2_z",90.),
                  ("tray_work_z",60.)):
        c.axes["0"].update(pos=z, target=z)
        c.post("hand_eye", "teach_z", key=key)
    assert not c.calls
    true = HandEye(960, 1040, 180, 2.5, -math.pi, 1, 83.)
    view = n._effective_doc()["place_view"]
    points = sample_plan(n._pose_limits(), view["r"])
    modes, phases = [], []
    def read():
        assert modes[-1] == n.vision_mode == "material_pickup"
        assert tuple(c.axes[k]["pos"] for k in "120") == (view["x"], view["r"], 83.)
        i = modes.count("material_pickup")
        phases.append(n._eye_step)
        c.refresh()
        if abort and i==2:
            assert http(n, "hand_eye", "stop")[0] == 200
        u,v = true.forward(*points[i-1])
        return [dict(captured=time.monotonic(),color_id=4,center_x=u,center_y=v,stable=True)]
    n._pick_materials = read
    # Exercise the real BridgeNode.set_vision_mode and the vision alias table.
    monkeypatch.setattr(ui, "SetVisionMode", NS(Request=NS))
    n.vision_mode_client = object()
    original_service = n._call_service
    def service(client, request, **kw):
        if client is not n.vision_mode_client:
            return original_service(client, request, **kw)
        modes.append(request.mode)
        assert request.reset_history == (request.mode != "idle")
        return NS(success=True, active_mode=normalize_vision_mode(request.mode), message="ok")
    n._call_service = service
    original = c.p.read_bytes()
    c.refresh()
    status, reply = http(n, "hand_eye", "calibrate", color=4)
    assert n._pose_owner is None and not n._mission_command_lock.locked()
    assert modes[-1]=="idle"
    if abort:
        assert status==409 and not reply["ok"] and c.p.read_bytes()==original
        assert modes==["material_pickup","idle"]*2
        return
    assert status==200,reply
    assert modes==["material_pickup","idle"]*4 and len(set(phases))==4
    saved=wc.read_doc(c.p)
    assert saved["hand_eye"]["L0_mm"] == pytest.approx(180)
    assert saved["vendor"]==[2,3] and saved["tray_turntable"]["foo"]=="keep"
    assert "ring_slots_saved" not in saved
    assert set(reply["rings"])==set("123") and reply["rings"]["2"]["x"]==pytest.approx(20.)
    n._pick_materials = lambda:[]
    assert c.post("readiness")["lamps"]["hand_eye"]
    for i in range(1,4):
        for action in ("test_place","test_pick"):
            c.post("ring_slot", action, ring_id=i, tray_idx=i-1, stacked=i==3)
    assert c.calls.count((2,0,9000))==2
    assert c.calls.count((2,0,6000))==6


@pytest.mark.parametrize("live,expected", [(-.25, 0.), (-.02, 0.), (0., 0.), (.17, .17)])
def test_teach_z_edge_save(cell, live, expected):
    cell.axes["0"].update(pos=live, target=0.)
    result = cell.post("hand_eye", "teach_z", key="ground_layer1_z")
    assert result["z"] == expected == wc.read_doc(cell.p)["ground_layer1_z"]
    assert not cell.calls


@pytest.mark.parametrize("live,error", [
    (-.251, "超出校准区间"), (150.251, "超出校准区间"),
    (150.06, "无法安全抬升"), (150.25, "无法安全抬升")])
def test_teach_z_edge_guard(cell, live, error):
    wc.update_file(cell.c, {"arm_limits":{"0":{"max_limit":150.}}})
    wc.update_file(cell.p, {"ground_layer1_z":15.})
    before = cell.p.read_bytes()
    cell.axes["0"].update(pos=live, target=0. if live < 0. else 150.)
    cell.refresh()
    status, result = http(cell.n, "hand_eye", "teach_z", key="ground_layer1_z")
    assert status in (400, 409) and not result["ok"] and error in str(result)
    assert cell.p.read_bytes() == before and not cell.calls


@pytest.mark.parametrize("request_mode,active,ok", [
    ("material", "material_pickup", True), ("material_pickup", "material", True),
    ("material", "material", True), ("material_pickup", "material_pickup", True),
    ("idle", "idle", True), ("idle", "material_pickup", False),
    ("material", "idle", False), ("material_pickup", "ring_station", False),
    ("idle", "", False)])
def test_eye_mode_receipts(cell, monkeypatch, request_mode, active, ok):
    n = cell.n
    before = cell.p.read_bytes()
    monkeypatch.setattr(ui, "SetVisionMode", NS(Request=NS))
    n.vision_mode_client = object()
    def service(client, req, **kw):
        assert client is n.vision_mode_client and req.mode == request_mode
        assert req.reset_history == (request_mode != "idle")
        return NS(success=True, active_mode=active, message="ok")
    n._call_service = service
    def probe(arm, color, read, mode, progress):
        mode(request_mode)
        raise RuntimeError("校验完成")
    monkeypatch.setattr(ui, "calibrate", probe)
    with pytest.raises(RuntimeError, match="校验完成" if ok else "视觉模式未切换"):
        n._eye_job("calibrate", {"color": 0})
    assert cell.p.read_bytes() == before and not cell.calls


@pytest.mark.parametrize("failure", ["wrong_mode", "refused", "bad_idle"])
def test_bad_vision_reply_preserves_file_and_releases_lease(cell, monkeypatch, failure):
    c, n = cell, cell.n
    wc.update_file(c.p, {"ground_layer1_z": 20.})
    original = c.p.read_bytes()
    modes = []
    def service(body):
        modes.append(body["mode"])
        if body["mode"] == "idle":
            return {"mode": "material_pickup" if failure == "bad_idle" else "idle"}
        if failure == "refused":
            raise RuntimeError("视觉服务拒绝")
        return {"mode": "turntable" if failure == "wrong_mode" else "material_pickup"}
    n.set_vision_mode = service
    def frame():
        assert failure == "bad_idle"
        c.refresh()
        return [dict(captured=time.monotonic(), color_id=4, center_x=920., center_y=540.)]
    n._pick_materials = frame
    c.refresh()
    status, reply = http(n, "hand_eye", "calibrate", color=4)
    assert status == 409 and not reply["ok"]
    assert modes == ["material_pickup", "idle"] and c.p.read_bytes() == original
    assert not n._mission_command_lock.locked() and n._pose_owner is None
    assert [axis for op, axis, _ in c.calls if op == 20] == [2]
