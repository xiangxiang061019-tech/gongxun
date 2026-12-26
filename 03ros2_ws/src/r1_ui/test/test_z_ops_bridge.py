"""Check actual UI service handoffs, the idle JPEG cache and the final tray gate."""
import threading
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_ui import bridge_node as ui
from r1_mission import workcell_config as wc
from r1_vision import pickup_detect
from r1_vision.vision_node import VisionNode
from test_grip_align_ui import ready, teach
from test_servo_tray import rig
from test_workcell_pick import cell, http


@pytest.mark.parametrize("action", ["coarse", "tray"])
@pytest.mark.parametrize("landing", [99.99, 99.20])
def test_quantised_feedback_at_ui_command_gate(cell, action, landing):
    c = cell
    wc.update_file(c.p, {"ground_layer2_z":75.})
    c.refresh()
    if action == "tray":
        c.send("save_load_pose", x=25., r=-40., work_z=20., safe_z=100.)
    else:
        teach(c, 2)
        ready(c)
    service = c.n._call_service
    def position(client, req, **kw):
        if req.op == 28:
            # The actual _pose_send has just rechecked the linked tray gate.
            # Do not add the legacy rig's third, manual-rotation gate here.
            c.calls.append((req.op, req.axis, req.target_cmm))
            return NS(success=True, message="ok")
        result = service(client, req, **kw)
        if req.op == 2 and req.axis == 0:
            c.axes["0"].update(pos=landing, arrived=True)
        return result
    c.n._call_service = position
    c.refresh()
    if action == "coarse":
        code, reply = http(c.n, "ring_slot", "coarse_move", ring_id=2)
        assert code == (200 if landing == 99.99 else 409), reply
    elif landing == 99.99:
        c.send("go_safe", slot=1)
        assert (28, 2, 1600) in c.calls
    else:
        with pytest.raises(RuntimeError, match=r"live=99\.20mm.*safe=100\.00mm"):
            c.send("go_safe", slot=1)
    assert [v for op, axis, v in c.calls if op == 2 and axis == 0] == [10000]
    if landing == 99.20:
        assert all(axis == 0 and op in (2, 3) for op, axis, _ in c.calls)


def test_manual_tray_rotation_and_calibration_keep_full_height(cell):
    c = cell
    wc.update_file(c.p, {"ground_layer2_z":75.})
    c.send("save_load_pose", x=25., r=-40., work_z=20., safe_z=100.)
    c.axes["0"].update(pos=99.99, target=100., arrived=True)
    c.refresh()
    with pytest.raises(RuntimeError, match="实测 Z"):
        c.send("move", slot=1)
    with pytest.raises(RuntimeError, match="实测 Z"):
        c.n.tray_cal_command(dict(action="enter"))
    assert not c.calls


@pytest.fixture
def camera():
    n = object.__new__(VisionNode)
    n._mode_lock = threading.RLock()
    n._station_qr = NS(activate=lambda enabled: None)
    n.ring_det = NS(reset=lambda: None)
    n.tracker = NS(_tracks=[])
    n._default_mode_flags = {}
    n._algo = dict(pickup=dict(module=pickup_detect, document=pickup_detect.default_document()))
    n._algo_count, n._algo_enable, n._algo_every = {}, {}, {}
    n._frames_in = n._frames_skipped = n._frames_done = n._decode_fail = 0
    n._min_interval = n._last_process = 0.
    n._reload_station = lambda mode: None
    n.get_logger = lambda: NS(info=lambda *a: None)
    n.center, n.max_count, n.slots = None, 6, {}
    assert n.set_vision_mode("idle", reset_history=False)[0]
    return n


@pytest.mark.parametrize("mode", ["material", "pickup", "turntable", "ring_station", "ring_stacking", "all"])
def test_ui_mode_wakes_on_next_exposure_and_returns_to_idle(camera, rig, monkeypatch, mode):
    n, bridge = camera, rig.n
    monkeypatch.setattr(ui, "SetVisionMode", NS(Request=NS))
    bridge.vision_mode_client = object()
    bridge._call_service = lambda client, req, **kw: n._on_set_mode(req, NS())
    probes = []
    monkeypatch.setattr(cv2, "imdecode", lambda *a: probes.append(1))
    n._on_image(NS(data=b"cold"))
    assert not probes
    response = bridge.set_vision_mode(dict(mode=mode))
    assert response["ok"] and response["mode"] == n._vision_mode != "idle"
    n.get_logger = lambda: NS(warning=lambda *a, **kw: None, info=lambda *a: None)
    n._on_image(NS(data=b"active"))
    assert probes == [1]
    assert bridge.set_vision_mode(dict(mode="idle"))["mode"] == "idle"
    n._on_image(NS(data=b"idle"))
    assert probes == [1]


def test_cold_pickup_runs_current_image_once_without_enabling_tracking(camera):
    n = camera
    jpeg = cv2.imencode(".jpg", np.full((120, 160, 3), 87, dtype=np.uint8))[1].tobytes()
    calls = []
    def scan(frame, rows):
        calls.append((frame.shape, round(frame.mean()), rows))
        return [NS(color_id=1, center_x=81., center_y=50., radius=12., score=1.)], None
    n._scan_cv = scan
    n._last_hits = [NS(color_id=2, center_x=33., center_y=45., radius=15.)]
    for _ in range(30):
        n._on_image(NS(data=jpeg))
    assert not calls and n._frames_done == 0
    result = n.algorithm_run("pickup")["result"]
    assert calls == [((120, 160, 3), 87, False)]
    assert result["materials"][0]["cx"] == 81. and not result["ready"]
    assert not result["enabled"] and n._vision_mode == "idle"
    assert n._last_hits[0].center_x == 33. and not n.tracker._tracks
    n._on_image(NS(data=jpeg))
    assert len(calls) == 1 and not n._frames_done
