"""Real HTTP dispatch, locks and arm commands with the parent rotary tray rig."""
import io
import json
import threading
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission import workcell_config as wc
from r1_mission.station_calibration import StationStore, view_pose
from r1_ui import bridge_node as ui
from test_servo_tray import configured, rig


def http(node, kind, action=None, **values):
    h = object.__new__(ui.Handler)
    h.bridge = node
    h.path = "/api/workcell/" + kind
    h._send_json = lambda data, status=200: (status, json.loads(json.dumps(data, allow_nan=False)))
    if action is None:
        h.path += "?color=" + str(values.get("color", 1))
        reply = []
        saved = h._send_json
        h._send_json = lambda *args: reply.append(saved(*args))
        h.do_GET()
        return reply[0]
    data = json.dumps(dict(values, action=action)).encode()
    h.rfile, h.headers = io.BytesIO(data), {"Content-Length": len(data)}
    reply = []
    saved = h._send_json
    h._send_json = lambda *args: reply.append(saved(*args))
    h.do_POST()
    return reply[0]


@pytest.fixture
def cell(rig, tmp_path):
    configured(rig)
    store = StationStore(tmp_path / "station_align.json", tmp_path / "ring_station.json")
    rig.n.station_controls = NS(store=store, http=threading.Lock(), active=False)
    for layer in ("turntable", "rings", "stacking"):
        disk = layer == "turntable"
        pts = [(960., 310.)] if disk else [(585., 540.), (960., 540.), (1335., 540.)]
        store.reference(layer, view_pose(rig.doc, layer), pts, radius=375.)
        matrix = (dict(turntable=dict(image_to_body_mm=[[.4, 0.], [0., -.4]])) if disk else
                  dict(correction_calibration=dict(chassis_image_to_motion=[[1,0,0],[0,1,0],[0,0,-1]])))
        wc.update_file(store.paths[layer], dict(matrix, micro_calibration=dict(complete=True)))
    rig.n.materials = [dict(color_id=1, center_x=960., center_y=540.)]
    def send(kind, action=None, **values):
        rig.refresh()
        rig.n.materials_captured_at = time.monotonic()
        code, answer = http(rig.n, kind, action, **values)
        assert code == 200 and answer["ok"], answer
        return answer
    rig.post = send
    rig.store = store
    return rig


def test_six_checks_uv_grab_z_rings_and_lossless_file(cell):
    c = cell
    before = wc.read_doc(c.p)
    files = [c.c, *c.store.paths.values()]
    saved = [p.read_bytes() for p in files]
    d = c.post("readiness")
    assert d["checks"] == dict(rings=True, stacking=True, turntable=True, tray_turntable=True,
                               below_grab=False, ring_slots=False)
    assert not d["ready"] and d["preview"]["ok"] and d["preview"]["x_mm"] == 2
    assert not c.post("readiness", color=3)["preview"]["ok"]
    c.n.materials[0].update(center_x=971., center_y=559.)
    c.post("below_grab", "teach_uv", color=6)  # sole material
    c.post("below_grab", "teach_grab_z")
    c.post("below_grab", "save_config", values=dict(sign_r=-1, px_per_mm_u=3.7))
    for idx in (1, 2, 3):
        c.axes["1"]["pos"] = 10 + idx
        c.post("ring_slot", "teach_layer1", ring_id=idx)
    c.axes["0"]["pos"] = 31.
    c.post("ring_slot", "teach_layer1", ring_id=1)
    c.axes["0"]["pos"] = 95.
    c.post("ring_slot", "teach_stack_z", ring_id=2)
    c.axes["0"]["pos"] = 22.
    c.post("ring_slot", "teach_layer1", ring_id=2)
    doc = wc.read_doc(c.p)
    cfg = doc["below_grab"]
    assert cfg["uv_saved"] and cfg["grab_z_saved"]
    assert (cfg["target_u"], cfg["target_v"], cfg["grab_z_mm"]) == (971., 559., 20.)
    assert cfg["sign_r"] == -1 and cfg["px_per_mm_u"] == 3.7
    assert doc["ring_slots_saved"] == dict.fromkeys("123", True)
    assert doc["ring_slots"]["1"]["stack_z"] == 91
    assert doc["ring_slots"]["2"] == dict(x=13., r=-50., work_z=22., stack_z=95., safe_z=100.)
    assert doc["ring_slots"]["3"]["stack_z"] == 80.
    assert all(before[k] == doc[k] for k in before if k != "ring_slots")
    d = c.post("readiness")
    assert all(d["checks"].values()) and not d["ready"] and "自动手眼" in d["message"]
    assert [p.read_bytes() for p in files] == saved and not c.calls
    wc.update_file(c.store.paths["stacking"], {"correction_calibration": {"chassis_image_to_motion": None}})
    wc.update_file(c.p, {"tray_turntable": {"captured_mask": 3}})
    d = c.post("readiness")
    assert d["checks"]["rings"] and not d["checks"]["stacking"] and not d["checks"]["tray_turntable"]
    assert "二层码垛" in d["message"] and "旋转托盘" in d["message"]


def test_benchctl_get_contracts(cell):
    from r1_mission import field_layout
    n = cell.n
    n.mission_status = n.task_message = n.odom = None
    n.materials_received_at = n.turntable_received_at = n.pickup_received_at = n.rings_received_at = None
    n.turntable_state = n.pickup_state = n.rings_state = None
    n.selected_zone, n.route_id, n.vision_mode = 1, 1, "material"
    n.base_pose_valid = n.mission_startup_scan_enabled = n.mission_wait_for_task_code = False
    n._execution_blocker = lambda now: ""
    n._home_status = n._plan_summary = lambda: {}
    n.events, n.task_progress, n.board_state = [], {}, {}
    n.layout = field_layout.default_layout()
    def get(path):
        h = object.__new__(ui.Handler)
        h.bridge, h.path = n, "/api/" + path
        result = []
        h._send_json = lambda doc, status=200: result.append((status, json.loads(json.dumps(doc))))
        h.do_GET()
        assert result[0][0] == 200, result
        return result[0][1]
    for endpoint in ("workcell/poses", "state"):
        tray = get(endpoint)["tray_turntable"]
        assert set(tray["slot_positions"]) == {"0", "1", "2"}
        assert tray["servo_id"] == 2 and tray["enabled"] and tray["selected_tray_slot"] in (0, 1, 2)
        assert 0 <= tray["captured_mask"] <= 7
        assert {"x", "r", "work_z", "safe_z", "saved"} <= set(tray["load_pose"])
    layout = get("field/layout")
    assert layout["ok"] and layout["revision"] == field_layout.revision(n.layout)


def test_stack_only_and_suggestion_clamp(cell):
    c = cell
    c.axes["0"]["pos"] = 110.
    c.post("ring_slot", "teach_stack_z", ring_id=1)
    assert not c.post("readiness")["ring_slots"]["1"]["saved"]
    c.post("ring_slot", "teach_layer1", ring_id=3)
    assert c.post("readiness")["ring_slots"]["3"]["stack_z"] == 130.


@pytest.fixture
def r1_cell(cell):
    wc.update_file(cell.c, {"arm_limits": {"0": {"max_limit": 100.}, "2": {"rotate_min_z_mm": 70.}}})
    cell.axes["2"]["rotate_min_z_mm"] = 70.
    wc.update_file(cell.p, {"ring_slots": {"1": dict(x=12., r=0., work_z=35., safe_z=90.)}})
    return cell


@pytest.mark.parametrize("action,z,expected", [("teach_layer1", 35., 95.), ("teach_stack_z", 98., 98.)])
def test_r1_ring_teaching_raises_safe_z_but_manual_save_is_strict(r1_cell, action, z, expected):
    c = r1_cell
    c.axes["0"]["pos"] = z
    reply = c.post("ring_slot", action, ring_id=1)
    doc = wc.read_doc(c.p)
    row = doc["ring_slots"]["1"]
    assert row == reply["ring_slots"]["1"]
    assert row["work_z"] == 35. and row["safe_z"] == row["stack_z"] == expected
    assert doc["ring_stack_z_saved"]["1"] is (action == "teach_stack_z")
    before = c.p.read_bytes()
    assert http(c.n, "ring_slot", "save", ring_id=1, values=dict(row, safe_z=expected-1))[0] == 400
    assert c.p.read_bytes() == before and not c.calls


def test_r1_ring_teaching_respects_gate_work_height_and_limits(r1_cell):
    c = r1_cell
    wc.update_file(c.p, {"ring_slots": {"1": {"safe_z": 45.}}})
    for action, z, safe in (("teach_stack_z", 55., 70.), ("teach_layer1", 92., 92.),
                            ("teach_layer1", 35., 92.)):
        c.axes["0"]["pos"] = z
        c.post("ring_slot", action, ring_id=1)
        assert wc.read_doc(c.p)["ring_slots"]["1"]["safe_z"] == safe
    before = c.p.read_bytes()
    c.axes["0"]["pos"] = 101.
    assert http(c.n, "ring_slot", "teach_stack_z", ring_id=1)[0] == 400
    assert c.p.read_bytes() == before and not c.calls


@pytest.mark.parametrize("problem", ["disconnected", "unhomed", "ops_offline"])
def test_offline_pick_config_saves_but_live_actions_stay_blocked(cell, problem):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    if problem == "disconnected":
        c.n.lower_status.clear()
        c.n.diagnostic_values.clear()
    elif problem == "unhomed":
        c.axes["0"]["homed"] = False
    else:
        c.n.odom = None
    row = dict(x=12., r=0., work_z=35., stack_z=95., safe_z=99.)
    c.post("below_grab", "save_config", values=dict(px_per_mm_u=3.7))
    c.post("ring_slot", "save", ring_id=1, values=row)
    doc = wc.read_doc(c.p)
    assert doc["below_grab"]["px_per_mm_u"] == 3.7 and doc["below_grab"]["uv_saved"]
    assert doc["ring_slots"]["1"] == row
    assert doc["ring_slots_saved"]["1"] and doc["ring_stack_z_saved"]["1"]
    before = c.p.read_bytes()
    for kind, actions in (("below_grab", ("teach_uv", "teach_grab_z", "dry_run", "pick_to_tray")),
                          ("ring_slot", ("teach_layer1", "teach_stack_z", "test_place", "test_pick"))):
        for action in actions:
            c.refresh()
            code, reply = http(c.n, kind, action, color=1, tray_idx=0, ring_id=1)
            assert code == 409 and not reply["ok"], (action, reply)
    assert c.p.read_bytes() == before and not c.calls and c.n._pose_owner is None


@pytest.mark.parametrize("kind,action,values", [
    ("below_grab", "save_config", dict(sign_r=-1)),
    ("ring_slot", "save", dict(x=12., r=0., work_z=35., stack_z=95., safe_z=99.)),
])
def test_pick_config_uses_mission_mutex_without_pose_job(cell, monkeypatch, kind, action, values):
    n = cell.n
    def forbidden(*args, **kwargs):
        pytest.fail("configuration saves must not require live motion checks or a bus lease")
    for obj, name in ((n, "_pose_job"), (n, "_pose_start_blocker"), (ui, "arm_positions"), (ui, "try_bus")):
        monkeypatch.setattr(obj, name, forbidden)
    def save(data):
        return http(n, kind, action, ring_id=1, values=data)[0]
    before = cell.p.read_bytes()
    n._pose_stop.set()
    n.mission_status.running = True
    assert save(values) == 409
    n.mission_status.running = False
    with n._mission_command_lock:
        assert save(values) == 409
    assert save({}) == 400
    assert cell.p.read_bytes() == before
    assert save(values) == 200 and n._pose_stop.is_set()
    assert not n._mission_command_lock.locked() and not cell.calls


@pytest.mark.parametrize("start_z", [12., 82., 127.])
def test_dry_only_xr_and_lift(cell, start_z):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    c.axes["0"]["pos"] = start_z
    c.n.materials[0].update(center_x=985., center_y=500.)
    c.post("below_grab", "dry_run", color=1, tray_idx=2)
    assert [axis for op,axis,v in c.calls] == ([0,1,2] if start_z < 82 else [1,2])
    assert all(op == 2 and (axis or v >= start_z*100) for op,axis,v in c.calls)
    assert c.axes["0"]["pos"] == max(start_z, 82.)


@pytest.mark.parametrize("action", ["test_pick", "test_place", "teach_layer1", "teach_stack_z"])
def test_busy_is_http_conflict(cell, action):
    cell.n.mission_status.running = True
    assert http(cell.n, "ring_slot", action, tray_idx=2, ring_id=3)[0] == 409
    assert not cell.calls


@pytest.mark.parametrize("problem", ["wheels", "bus", "busy", "gate", "unhomed", "slot", "stale"])
def test_denied_before_motion(cell, monkeypatch, problem):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    if problem == "wheels": c.n.diagnostic_values["wheel_rpm"] = "1,0,0,0"
    if problem == "bus": monkeypatch.setattr(ui, "try_bus", lambda:None)
    if problem == "busy": c.n.mission_status.running = True
    if problem == "gate": c.axes["2"]["rotate_min_z_mm"] = 70
    if problem == "unhomed": c.axes["0"].update(homed=False)
    if problem == "slot": wc.update_file(c.p, {"tray_turntable": {"captured_mask": 6}})
    if problem == "stale": c.n.materials_captured_at -= .61
    status, doc = http(c.n, "below_grab", "dry_run", color=1, tray_idx=0)
    assert status >= 400 and not doc["ok"] and not c.calls and c.n._pose_owner is None
    if problem in ("bus", "busy"):
        assert status == 409


def test_stop_during_lease_acquisition_is_not_lost(cell, monkeypatch):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    acquire = ui.try_bus
    def interrupted():
        lease = acquire()
        assert http(c.n, "below_grab", "stop")[0] == 200
        return lease
    monkeypatch.setattr(ui, "try_bus", interrupted)
    assert http(c.n, "below_grab", "dry_run", color=1, tray_idx=1)[0] == 409
    assert not c.calls and c.n._pose_owner is None and c.n._pose_stop.is_set()


def test_taught_z_above_safe_is_not_ready(cell):
    cell.post("below_grab", "teach_uv", color=1)
    cell.axes["0"]["pos"] = 105
    cell.post("below_grab", "teach_grab_z")
    status = cell.post("readiness")
    assert not status["checks"]["below_grab"] and "安全高度" in status["errors"]["below_grab"]


def test_uv_requires_unambiguous_live_exposure_and_valid_params(cell):
    c = cell
    c.n.materials.append(dict(color_id=1, center_x=930., center_y=620.))
    before = c.p.read_bytes()
    # Disk setup can outlive the simulated standstill sample. Keep all
    # telemetry fresh so the rejection below specifically exercises vision.
    c.refresh()
    c.n.materials_captured_at = time.monotonic()
    for color in (1, 2):
        assert http(c.n, "below_grab", "teach_uv", color=color)[0] == 400
    assert http(c.n, "below_grab", "save_config", values={"sign_x": 0})[0] == 400
    assert http(c.n, "ring_slot", "save", ring_id=2, values=dict(
        x=12., r=0., safe_z=49., work_z=20., stack_z=82.))[0] == 400
    assert c.p.read_bytes() == before and not c.calls
    c.n.materials[0].update(color_id=3)
    assert c.post("below_grab", "teach_uv", color=1)["below_grab"]["target_u"] == 930.


@pytest.mark.parametrize("action,stacked,z", [("test_pick", False, 33), ("test_place", False, 33),
                                               ("test_place", True, 106)])
def test_ring_http_real_sequence(cell, action, stacked, z):
    c = cell
    c.post("ring_slot", "save", ring_id=2, values=dict(x=27., r=39., work_z=33., stack_z=106., safe_z=118.))
    c.post("ring_slot", action, ring_id=2, tray_idx=2, stacked=stacked)
    height = c.calls.index((2,0,z*100))
    turn = c.calls.index((28,2,2700))
    assert (height < turn) == (action == "test_pick")
    assert c.calls.count((28,2,2700)) == 1
    assert (2,0,1900) in c.calls and (2,0,11800) in c.calls


def test_pick_waits_then_idles_and_returns_to_observation(cell):
    c = cell
    c.post("below_grab", "teach_uv", color=1)
    c.post("below_grab", "teach_grab_z")
    c.post("below_grab", "save_config", values=dict(still_dwell_s=.06, wait_timeout_s=1.))
    for idx, k in enumerate("zxr"):
        c.axes[str(idx)]["pos"] = c.doc["turntable_view"][k]
    modes = []
    c.n.set_vision_mode = lambda body:modes.append(body["mode"])
    def fresh():
        assert modes[-1] == "material" and not c.calls
        c.refresh()
        return [dict(c.n.materials[0], captured=time.monotonic())]
    c.n._pick_materials = fresh
    c.post("below_grab", "pick_to_tray", tray_idx=1, color=1)
    assert modes == ["material", "idle"]
    assert c.calls.index((2,0,2000)) < c.calls.index((28,2,1600)) < c.calls.index((2,0,1900))
    assert [c.axes[str(j)]["pos"] for j in range(3)] == [82, 2, 22]


@pytest.mark.parametrize("route", ["below_grab", "ring_slot"])
def test_stop_bypasses_active_http_and_lease(cell, route):
    c = cell
    c.post("ring_slot", "teach_layer1", ring_id=2)
    entered, resume = threading.Event(), threading.Event()
    old = c.n._call_service
    def block(client, req, **kwargs):
        res = old(client, req, **kwargs)
        if req.op == 28:
            entered.set()
            assert resume.wait(2.)
        return res
    c.n._call_service = block
    result = []
    thread = threading.Thread(target=lambda:result.append(http(c.n, "ring_slot", "test_place",
                                                              ring_id=2, tray_idx=0)))
    thread.start()
    try:
        assert entered.wait(2.) and c.n.station_controls.http.locked()
        assert http(c.n, "below_grab", "teach_grab_z")[0] == 409
        c.n.mission_status.running = True
        assert http(c.n, route, "stop")[0] == 200
        assert c.n._pose_stop.is_set() and c.calls[-3:] == [(3,j,0) for j in range(3)]
    finally:
        resume.set()
        thread.join(3.)
    assert not thread.is_alive() and not result[0][1]["ok"] and c.n._pose_owner is None
    assert (2,0,1900) not in c.calls and not c.n.station_controls.http.locked()
