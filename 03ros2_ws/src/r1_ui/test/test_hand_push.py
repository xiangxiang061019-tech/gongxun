"""Loopback HTTP, simulated ROS observations and real arm/view/lease gates."""
import json
import math
import threading
import time
from http.server import ThreadingHTTPServer
from types import SimpleNamespace as NS
import urllib.request
import urllib.error

import pytest

from r1_mission import station_runtime, workcell_config as wc
from r1_mission.station_calibration import StationStore, view_pose
from r1_ui import bridge_node as ui
from r1_ui.station_controls import StationControls
from r1_ui.ring_calib_session import MODES, RingCalibSession, sample_static
from test_servo_tray import rig


@pytest.fixture
def bench(rig, tmp_path, monkeypatch):
    n = rig.n
    n.board_api = "http://127.0.0.1:0"
    n.base_pose_valid, n.odom_timeout_s = True, .3
    n.vision_mode_client = object()
    monkeypatch.setattr(ui, "SetVisionMode", NS(Request=NS))
    wc.update_file(rig.p, {"place_view":dict(z=81.,x=13.,r=-65.,stack_z=109.),
                           "turntable_view":dict(z=88.,x=33.,r=-88.)})
    paths = (tmp_path/"r1_mission/station_align.json", tmp_path/"r1_vision/ring_station.json")
    paths[0].parent.mkdir()
    paths[0].write_text('{"station_offsets_mm":{"RAW_PICK_1":{"forward_mm":5}},"extra":42}', encoding="utf8")
    monkeypatch.setattr(ui, "RingCalibSession", lambda *a, **kw:RingCalibSession(*a, **kw,
        station_align_path=paths[0], ring_station_path=paths[1]))
    n._init_hand_push()
    blocked = []
    def no_motor(*args, **kwargs):
        blocked.append((args, kwargs))
        raise AssertionError("base or station request")
    n._servo_publish_cmd_vel = no_motor
    n.cmd_pub = NS(publish=no_motor)
    n.group = None
    n.create_publisher = lambda *a: NS(publish=no_motor)
    n.create_subscription = lambda *a, **kw: None
    n.station_controls = StationControls(n, lambda: wc.read_doc(rig.p))
    n.station_controls.kind, n.station_controls.error = "error", "原微动失败"
    n.station_controls.stage = "ROUGH_1"
    service = n._call_service
    modes = []
    def svc(client, req, **kw):
        if client is n.vision_mode_client:
            assert req.reset_history
            modes.append(req.mode)
            return NS(success=True, active_mode=req.mode, message="ok")
        if client is not n.arm_client:
            no_motor(client,req)
        return service(client,req,**kw)
    n._call_service = svc
    n.get_clock = lambda: NS(now=lambda:NS(nanoseconds=time.monotonic_ns()))
    state = NS(disp=(0.,0.,0.), offline=False, layer="rings", radius=543., blocked=blocked,
               store=StationStore(*paths), modes=modes, poses=wc.read_doc(rig.p), n=n,
               saved=rig.p.read_bytes(), arm=rig.c.read_bytes(), rig=rig)
    def update():
        x,y,a = state.disp
        # Ref faces +90 degrees. Always report the displacement in body axes.
        theta = math.radians(90.+a)/2
        pose = NS(position=NS(x=.9-y/1000, y=1.1+x/1000),
                  orientation=NS(x=0.,y=0.,z=math.sin(theta),w=math.cos(theta)))
        rig.refresh()
        n._on_base_pose_valid(NS(data=True))
        if state.offline:
            n.odom = None
        else:
            n._on_odom(NS(pose=NS(pose=pose),twist=NS(twist=NS(
                linear=NS(x=0.,y=0.),angular=NS(z=0.)))))
    state.update = update
    def sample(layer, read, guard):
        assert modes[-1] == MODES[layer]
        frames = []
        def feed():
            update()
            stamp = time.monotonic_ns()
            sec, ns = divmod(stamp, 10**9)
            header = NS(stamp=NS(sec=sec,nanosec=ns))
            dx, dy, a = state.disp
            j = (-3., 1., 3., -1., 0.)[len(frames)%5]
            frames.append(stamp)
            if layer == "turntable":
                n._on_turntable(NS(header=header,detected=True,stable=True,
                    center_x_px=960.-dx/.276+j, center_y_px=540.+dy/.276,
                    radius_px=state.radius+j, visible_arc_deg=92.,fit_rms_px=2.,
                    confidence=.95,process_ms=9.,tracking_mode="full",detail="synthetic"))
            else:
                c,s = math.cos(math.radians(a)),math.sin(math.radians(a))
                pts = [NS(center_x=960.-dx/.4+j+d*c,center_y=540.+dy/.4+d*s) for d in (-375,0,375)]
                n._on_rings(NS(header=header,detected=True,stable=True,calibrated=False,
                    within_tolerance=False,confidence=.98,station_yaw_deg=a,angle_error_deg=0.,
                    error_x_mm=0.,error_y_mm=0.,position_error_mm=0.,process_ms=5.,
                    scope="stacked" if layer=="stacking" else "full",detail="synthetic",rings=pts))
            return read()
        # Poll a 50 Hz stream, preserving the production header/freshness checks.
        def camera():
            time.sleep(.02)
            return feed()
        obs = sample_static(layer, camera, guard)
        assert len(set(obs["stamps_ns"])) == 5
        return obs
    monkeypatch.setattr(ui, "sample_static", sample)
    class API(ui.Handler):
        bridge = n
        def log_message(self, *args):
            pass
    server = ThreadingHTTPServer(("127.0.0.1",0),API)
    runner = threading.Thread(target=server.serve_forever,kwargs={"poll_interval":.02},daemon=True)
    runner.start()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def request(action, code=200, **kw):
        update()
        path = "/api/"+action if action.startswith("stations/") else "/api/ring_calib/"+action
        payload = None if "status" in path else json.dumps(kw).encode()
        req = urllib.request.Request(f"http://127.0.0.1:{server.server_port}"+path,data=payload,
                                     headers={"Content-Type":"application/json"})
        try:
            reply = opener.open(req,timeout=12.)
        except urllib.error.HTTPError as exc:
            reply = exc
        with reply:
            data = json.load(reply)
        assert reply.code == code, (action, reply.code, data)
        return data
    state.request = request
    yield state
    server.shutdown()
    server.server_close()
    runner.join(2)
    assert blocked == [] and n._pose_owner is None
    assert rig.p.read_bytes() == state.saved and rig.c.read_bytes() == state.arm


@pytest.mark.parametrize("mode", ["ops", "offline", "forced"])
@pytest.mark.parametrize("already_open", [False, True])
def test_http_full_hand_push_and_preflight(bench, mode, already_open):
    b, call = bench, bench.request
    # Simulate a reporting servo. A closed claw opens on the first view.
    b.n.lower_status["gripper_cal"]["open_raw"] = 2401
    def gripper_feedback():
        is_open = already_open or (20, 2, 0) in b.rig.calls
        grip = dict(pos=2401 if is_open else 1051, rx_mono=time.monotonic(), moving=False, online=True)
        return grip, b.n.lower_status["gripper_cal"]
    b.n._read_servo_status = gripper_feedback
    for layer in MODES:
        table = layer=="turntable"
        options = dict(layer=layer) if layer!="rings" else {}
        b.offline = False
        b.disp = (0.,0.,0.)
        assert call("view",**options)["mode"] == MODES[layer]
        marks = len(b.rig.calls)
        b.offline = mode=="offline"
        status = call("status?layer="+layer)
        assert status["layer"] == layer and status["odom_ready"] != b.offline
        steps = [("ref",(0.,0.,0.)),("x",(27.,0.,0.)),("x",(30.,0.,0.)),("y",(0.,30.,0.))]
        if table:
            assert not call("capture",400,step="yaw",**options)["ok"]
        else:
            steps.append(("yaw",(0.,0.,5.)))
        for key,disp in steps:
            b.disp = disp
            args = {}
            if key!="ref":
                args["manual_disp" if mode=="forced" else "fallback_disp"] = disp if mode!="ops" else [9.,9.,0.]
            cap = call("capture",step=key,**options,**args)
            if key!="ref":
                assert cap["source"] == ("odom" if mode=="ops" else "manual")
                assert cap["disp_mm_deg"] == pytest.approx(disp)
            if table:
                assert cap["radius_px"] == 543.
        assert cap["status"]["session"]["ready_to_solve"]
        prior = {k:f.read_bytes() for k,f in b.store.paths.items() if k!=layer and f.exists()}
        count = len(b.modes)
        saved = call("solve",**options)
        assert len(b.modes)==count+1 and b.modes[-1]==MODES[layer] and saved["reloaded"]
        assert saved["stations"]["profiles"][layer]["ready"]
        assert saved["stations"]["kind"]=="done" and not saved["stations"]["error"]
        assert len(b.rig.calls)==marks
        doc = b.store.read(layer)
        assert doc["calibrated_view_pose"]==view_pose(b.poses,layer)
        micro = doc["micro_calibration"]
        assert micro["complete"] is True and micro["method"]=="hand_push"
        assert micro["measured"][0]==pytest.approx([30.,0.,0.])
        matrix = b.store.load(layer,view_pose(b.poses,layer)).matrix
        if table:
            assert doc["turntable"]["calibrated_view_pose"]==view_pose(b.poses,layer)
            assert doc["turntable"]["reference_radius_px"]==543.
            assert doc["turntable"]["ref_x_px"]==960. and doc["turntable"]["ref_y_px"]==540.
            assert matrix[0] == pytest.approx([.276,0.]) and matrix[1] == pytest.approx([0.,-.276])
            assert doc["extra"]==42 and b.store.offset("RAW_PICK_1")== (5.,0.)
        else:
            assert doc["layer"]==layer and len(matrix)==3
            assert matrix[2]==pytest.approx([0.,0.,-1.])
            if layer=="stacking":
                assert doc["calibrated_view_pose"]["z"]==109.
        assert all(b.store.paths[k].read_bytes()==v for k,v in prior.items())
        print(mode, layer, "matrix", matrix, "reload", b.modes[-1])
        assert call("stations/status")["profiles"][layer]["ready"]
        assert not call("reset",**options)["status"]["session"]["ready_to_solve"]
    node = NS(enable_visual_align=True, publish_map_to_odom=True, _station_store=b.store,
              _ops_corrector=NS(cfg=NS(enabled=True, correct_yaw=True)),
              mission=NS(checkpoints=[NS(stage=s) for s in ("RAW_PICK_1","ROUGH_1","STORAGE_2","QR_SCAN")]))
    station_runtime.preflight(node,b.poses)
    assert all(row["ready"] for row in call("stations/status")["profiles"].values())
    if already_open:
        assert b.rig.calls and all(op==2 for op,axis,_ in b.rig.calls)
    else:
        assert [cmd for cmd in b.rig.calls if cmd[0] != 2] == [(20, 2, 0)]
        assert any(op == 2 for op, _, _ in b.rig.calls)
    print(mode, "preflight PASS, chassis requests",len(b.blocked))


def test_rejects_bad_inputs_and_preserves_siblings(bench,monkeypatch):
    b, call = bench, bench.request
    assert not call("status?layer=unknown",400)["ok"]
    assert not call("capture?layer=rings",400,layer="stacking",step="ref")["ok"]
    original = b.store.paths["turntable"].read_bytes()
    call("view",layer="turntable")
    call("capture",step="ref",layer="turntable")
    assert not call("status")["session"]["steps"]["ref"]["captured"]
    b.radius = 630.
    b.disp = (30.,0.,0.)
    assert not call("capture",400,step="x",layer="turntable")["ok"]
    assert not call("solve",400,layer="turntable")["ok"]
    b.rig.axes["2"]["target"] += 1.
    assert not call("capture",400,step="ref",layer="turntable")["ok"]
    b.rig.axes["2"]["target"] -= 1.
    b.n.diagnostic_values["wheel_rpm"]="0,0,0,1"
    assert not call("capture",400,step="ref",layer="turntable")["ok"]
    b.n.diagnostic_values["wheel_rpm"]="0,0,0,0"
    b.n.diagnostic_values["emergency_stop"]="True"
    assert not call("capture",400,step="ref",layer="turntable")["ok"]
    b.n.diagnostic_values["emergency_stop"]="False"
    b.offline=True
    assert not call("view",400,layer="stacking")["ok"]
    monkeypatch.setattr(ui,"try_bus",lambda:None)
    assert not call("capture",400,step="ref",layer="turntable")["ok"]
    assert b.store.paths["turntable"].read_bytes()==original


def test_static_rejects_stale_duplicate_or_cross_layer():
    for wrong in ("stacking","turntable"):
        t = [10.]
        def read():
            return dict(layer=wrong,stamp_ns=555,captured=t[0],detected=True,stable=True,
                        centres=((960.,540.),),radius_px=543.)
        with pytest.raises(RuntimeError, match="无新相机帧"):
            sample_static("turntable",read,lambda:None,now=lambda:t[0],
                          sleep=lambda dt:t.__setitem__(0,t[0]+dt))


@pytest.mark.parametrize("problem", ["degenerate", "scale", "changed_file", "changed_view"])
def test_never_overwrite_after_bad_solve_or_change(tmp_path, problem):
    path = tmp_path/"station_align.json"
    path.write_text('{"preserve":true}', encoding="utf8")
    view = dict(z=90.,x=20.,r=-80.)
    at = [960., 540.]
    reloads = []
    session = RingCalibSession("offline", layer="turntable",
        station_align_path=path, ring_station_path=tmp_path/"ring_station.json",
        view_provider=lambda:dict(view),
        sampler=lambda *a,**kw:dict(centers_px=[tuple(at)],radius_px=543.),
        reloader=lambda *a:reloads.append(1))
    session.capture_step("ref")
    at[:] = [860., 540.]
    session.capture_step("x",manual_disp=[30.,0.,0.])
    at[:] = [900., 540.] if problem=="degenerate" else [960., 640.]
    session.capture_step("y",manual_disp=[0.,100. if problem=="scale" else 30.,0.])
    if problem=="changed_file":
        path.write_text('{"new":true}', encoding="utf8")
    if problem=="changed_view":
        view["z"] += .1
    before = path.read_bytes()
    with pytest.raises((ValueError,RuntimeError)):
        session.solve_and_save()
    assert path.read_bytes()==before and not reloads
