"""Real HTTP dispatch with ROS service doubles and the rotary workcell rig."""
import io
import json
import math
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission import workcell_config as wc
from r1_ui import bridge_node as ui
from test_servo_tray import rig
from test_workcell_pick import cell, http


def options(n, body=None):
    h = object.__new__(ui.Handler)
    h.bridge, h.path = n, "/api/mission/align_only"
    result = []
    h._send_json = lambda data, status=200: result.append((status, data))
    if body is None:
        h.do_GET()
    else:
        raw = json.dumps(body).encode()
        h.rfile, h.headers = io.BytesIO(raw), {"Content-Length": len(raw)}
        h.do_POST()
    return result[0]


@pytest.fixture
def params(cell):
    n = cell.n
    n._options_lock = threading.RLock()
    n._get_options, n._set_options = object(), object()
    state = dict(station_align_only=False, enable_station_ops=False)
    writes = []
    def call(client, req, timeout):
        if client is n._get_options:
            assert req.names == ["station_align_only", "enable_station_ops"]
            return NS(values=[NS(type=1, bool_value=state[k]) for k in req.names])
        assert client is n._set_options and n._mission_command_lock.locked()
        p, = req.parameters
        assert p.name == "station_align_only" and p.value.type == 1
        state[p.name] = p.value.bool_value
        writes.append(p.value.bool_value)
        return NS(results=[NS(successful=True)])
    n._call_service = call
    return n, state, writes


def test_options_service_roundtrip_and_competition_guard(params):
    n, state, writes = params
    assert options(n) == (200, dict(ok=True, enabled=False, **state))
    assert options(n, {"enabled": True}) == (200, dict(ok=True, enabled=True, **state))
    assert n._mission_options == state
    assert options(n, {"enabled": "false"})[0] == 400
    state["enable_station_ops"] = True
    assert options(n, {"enabled": False})[0] == 200
    code, body = options(n, {"enabled": True})
    assert code == 409 and "比赛档" in body["error"]
    assert writes == [True, False] and not n._mission_command_lock.locked()


@pytest.mark.parametrize("busy", ["mission", "bench", "lock", "http", "stale"])
def test_options_409_without_writes(params, busy):
    n, _, writes = params
    if busy == "mission": n.mission_status.running = True
    if busy == "bench": n.station_controls.active = True
    if busy == "stale": n._mission_rx -= 2.
    lock = {"lock": n._mission_command_lock, "http": n.station_controls.http}.get(busy, threading.Lock())
    with lock:
        assert options(n, {"enabled": True})[0] == 409
    assert not writes


@pytest.mark.parametrize("stations,align", [(False, False), (False, True), (True, False), (True, True)])
def test_web_start_only_cancels_default_qr_wait_for_align_only(params, monkeypatch, stations, align):
    n, state, _ = params
    state.update(station_align_only=align, enable_station_ops=stations)
    n.mission_wait_for_task_code, n.mission_startup_scan_enabled = True, False
    n._plan_summary = lambda: dict(available=True, zone=1, revision=5)
    n._execution_blocker = lambda now: ""
    monkeypatch.setattr(ui, "RunMission", NS(Goal=NS))
    goals = []
    handle = NS(accepted=True, get_result_async=lambda: NS(add_done_callback=lambda cb: None))
    n.mission_client = NS(wait_for_server=lambda **kw: True,
                          send_goal_async=lambda goal: goals.append(goal) or NS(result=lambda: handle))
    n._wait_event = lambda *args: True
    n._start_replay_if_configured = lambda: None
    n._log = lambda msg: None
    n.route_id = 0
    if stations and align:
        with pytest.raises(RuntimeError, match="比赛档"):
            n._submit_mission(zone=1, revision=5)
        assert not goals
    else:
        assert n._submit_mission(zone=1, revision=5) == {"route_id": 1}
        assert len(goals) == 1 and goals[0].wait_for_task_code is (not align)


def teach(c, idx, x=5., r=-10., safe=100.):
    c.post("ring_slot", "save", ring_id=idx, values=dict(
        x=x, r=r, safe_z=safe, work_z=20., stack_z=80.))


def ready(c):
    # Synthetic fixed optical center, middle ring (5, 90), independent of legacy teachings.
    wc.update_file(c.p, {"ground_layer1_z":20., "ground_layer2_z":75.,
        "hand_eye":dict(u_O=960.,v_O=952.5,L0_mm=160.,ppm=2.5,
                        theta0_rad=-math.pi,s_r=1,calib_view_z_mm=83.)})
    wc.update_file(c.p, {"tray_turntable": {"enabled": False, "captured_mask": 0,
                                             "load_pose": {"saved": False}}})
    c.refresh()
    return c.p.read_bytes()


@pytest.mark.parametrize("idx", [1, 2, 3])
@pytest.mark.parametrize("z", [20., 100., 115.])
def test_coarse_ignores_legacy_anchor_uses_ground_scale_and_never_descends(cell, idx, z):
    c = cell
    teach(c, 1, 7.)
    teach(c, 2)
    teach(c, 3, 3.)
    c.axes["0"]["pos"] = z
    before = ready(c)
    res = c.post("ring_slot", "coarse_move", ring_id=idx, tray_idx=99)
    dx = (idx - 2)*150.
    x = round(math.hypot(165., dx)-160., 2)
    r = round(90 + math.degrees(math.atan2(dx, 165.)), 2)
    assert res["ok"] and res["ring_id"] == idx and round(res["x_mm"],2)==x and round(res["r_deg"],2)==r
    assert c.calls == ([(2, 0, 10000)] if z < 100 else []) + [(2, 1, round(x*100)), (2, 2, round(r*100))]
    assert c.p.read_bytes() == before


def test_coarse_ignores_bad_legacy_z(cell):
    c = cell
    teach(c, 3)
    teach(c, 1, x=4.)
    wc.update_file(c.p, {"ring_slots": {"2": {"safe_z": 150.}}})
    before = ready(c)
    res = c.post("ring_slot", "coarse_move", ring_id=2)
    assert res["x_mm"] == 5. and c.calls[0] == (2, 0, 10000)
    assert c.p.read_bytes() == before


def test_no_coarse_uv_fallback_without_hand_eye(cell):
    c = cell
    before = ready(c)
    wc.update_file(c.p, {"hand_eye":None})
    before = c.p.read_bytes()
    code, res = http(c.n, "ring_slot", "coarse_move", ring_id=2)
    assert code == 400 and "自动手眼" in res["error"]
    assert not c.calls and c.p.read_bytes() == before
    c.post("below_grab", "teach_uv", color=1)
    before = c.p.read_bytes()
    assert http(c.n, "ring_slot", "coarse_move", ring_id=2)[0] == 400
    assert c.p.read_bytes() == before and all(op == 2 for op, _, _ in c.calls)


@pytest.mark.parametrize("reason", ["limit", "direct_limit", "busy", "gate", "cal", "unhomed", "lease", "ops"])
def test_coarse_denied_before_lift(cell, monkeypatch, reason):
    c = cell
    teach(c, 2, x=78. if reason == "limit" else 5.)
    if reason == "direct_limit": wc.update_file(c.p, {"ring_slots": {"2": {"x": 101.}}})
    if reason == "busy": c.n.mission_status.running = True
    if reason == "gate": c.axes["2"]["rotate_min_z_mm"] = 99.
    if reason == "cal": c.n.lower_status["gripper_cal"]["active"] = True
    if reason == "unhomed": c.axes["0"]["homed"] = False
    if reason == "lease": monkeypatch.setattr(ui, "try_bus", lambda: None)
    if reason == "ops": c.n.odom = None
    before = ready(c)
    if reason in ("limit", "direct_limit"):
        wc.update_file(c.p, {"hand_eye":{"v_O":1200.}})
        before=c.p.read_bytes()
    code, res = http(c.n, "ring_slot", "coarse_move", ring_id=2 if reason == "direct_limit" else 3)
    assert code == (400 if reason in ("limit","direct_limit") else 409) and not res["ok"], res
    assert not c.calls and c.p.read_bytes() == before and c.n._pose_owner is None


def test_coarse_stop_on_lift_blocks_xr(cell):
    c = cell
    teach(c, 2)
    before = ready(c)
    send = c.n._call_service
    def interrupted(client, req, **kw):
        reply = send(client, req, **kw)
        if req.op == 2:
            assert http(c.n, "ring_slot", "stop")[0] == 200
        return reply
    c.n._call_service = interrupted
    assert http(c.n, "ring_slot", "coarse_move", ring_id=1)[0] == 409
    assert c.calls[0] == (2, 0, 10000) and all(op == 3 for op, _, _ in c.calls[1:])
    assert c.p.read_bytes() == before and c.n._pose_stop.is_set() and c.n._pose_owner is None
