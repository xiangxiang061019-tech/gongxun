"""HTTP, mission lease, atomic commit, calibration status and compatibility."""
from dataclasses import asdict
import json
import math
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission import station_bench as sb
from r1_mission import workcell_config as wc
from r1_mission.camera_ops_extrinsic import KEY, MODE, Extrinsic, map_pixels
from r1_mission.drive_plan import Pose
from r1_mission.field_layout import default_layout, locations
from r1_mission.hand_eye import HandEye
from r1_mission.mission_drive import Reading
from r1_ui.station_controls import StationControls
from test_servo_tray import rig
from test_workcell_pick import cell, http
from test_station_controls import back, front, msg

API = "camera_ops_extrinsic"
VIEW = dict(z=110., x=0., r=90.)


def example():
    return Extrinsic(960.,1127.5,2.5,((-1.,0.),(0.,1.)),0.,.14,.36,.08,VIEW)


def joint(c):
    n = c.n
    sent = []
    n.layout = default_layout()
    n.group = None
    n.ring_calib = NS(station_align_path=c.store.paths["turntable"],ring_station_path=c.store.paths["rings"])
    n.create_subscription = lambda *a,**kw:None
    n.create_publisher = lambda *a:NS(publish=lambda x:sent.append(json.loads(x.data)),get_subscription_count=lambda:1)
    n.station_controls = StationControls(n,n._effective_doc)
    c.refresh()
    return sent


def setup(c, *, old=False):
    sent = joint(c)
    ext = example()
    pivot = ext.pixel((0.,-35.))
    nominal = locations(default_layout())["ROUGH"]
    pts = map_pixels(ext,"ROUGH_1",nominal)
    scan = dict(cx=960.,cy=540.,ppm=2.5,u_O=pivot[0],v_O=pivot[1],view_pose=VIEW,
                H_cam_mm=387.,s_r=1,rot_rms_mm=.1,ring_centers_px=pts)
    hand = HandEye(*pivot,180.,2.5,-math.pi,1,VIEW["z"])
    wc.update_file(c.p, {KEY:ext.document(), "place_view":dict(VIEW,stack_z=122.), "hand_eye":asdict(hand),
                          "hand_eye_scan":scan, "ground_layer1_z":20., "ground_layer2_z":80.,
                          "turntable_grab_z":37., "tray_work_z":52.})
    if not old:
        for layer in ("rings","stacking"):
            c.store.paths[layer].unlink()
    return sent


def test_no_old_references_required_and_no_blind_trial(cell):
    c=cell
    sent=setup(c)
    ready=c.post("readiness")
    assert ready["lamps"]["rings"] and ready["lamps"]["stacking"] and ready["rings_ready"]
    assert ready["camera_ops"]["arm_offset_body_mm"]==pytest.approx([0.,-35.])
    assert ready["solutions"]["2"]["1"]["source"]=="地图预估"
    assert all(entry["direct"] and entry["ready"] for key,entry in c.n.station_controls.status()["profiles"].items()
               if key!="turntable")
    assert not sent and not c.calls
    c.refresh()
    code,reply=http(c.n,"ring_slot","test_place",stacked=False,ring_id=1,tray_idx=0)
    assert code!=200 and not reply["ok"] and not [x for x in c.calls if x[0]==2]
    assert not c.store.paths["rings"].exists() and not c.store.paths["stacking"].exists()


@pytest.mark.parametrize("axis", "zxr")
def test_edited_dock_denied_until_recalibration(cell,axis):
    c=cell
    setup(c)
    prior=wc.read_doc(c.p)[KEY]
    res=c.n.workcell_pose_command(dict(action="save",pose="place_view",values={**VIEW,axis:VIEW[axis]+.01}))
    assert "重新标定" in res["warnings"][KEY]
    ready=c.post("readiness")
    assert not ready["rings_ready"] and not ready["lamps"]["rings"] and not ready["lamps"]["stacking"]
    assert "place_view" in c.n.station_controls.status()["profiles"]["rings"]["error"]
    code,reply=http(c.n,API,"mode",mode="direct",confirmed=True)
    assert code!=200 and not reply["ok"] and wc.read_doc(c.p)[KEY]==prior


def test_stack_height_edit_does_not_invalidate_ground(cell):
    c=cell
    setup(c)
    res=c.n.workcell_pose_command(dict(action="save",pose="place_view",use_stack_z=True,
                                     values={"stack_z":121.99}))
    assert KEY not in res["warnings"] and c.post("readiness")["rings_ready"]


def test_mode_switch_keeps_both_configs(cell):
    c=cell
    setup(c, old=True)
    files={path:path.read_bytes() for path in c.store.paths.values()}
    before=wc.read_doc(c.p)
    for mode in ("legacy","direct"):
        res=c.post(API,"mode",mode=mode,confirmed=True)
        assert res["camera_ops"]["enabled"] is (mode=="direct")
        data=wc.read_doc(c.p)
        assert data=={**before,MODE:mode}
        assert c.post("readiness")["camera_ops"]["mode"]==mode
    assert all(p.read_bytes()==value for p,value in files.items()) and not c.calls


@pytest.mark.parametrize("body", [
    dict(action="calibrate",stage="RAW_PICK_1",confirmed=True),
    dict(action="calibrate",stage="RAW_PICK_2",confirmed=True),
    dict(action="calibrate",stage="QR_SCAN",confirmed=True),
    dict(action="calibrate",stage="STORAGE_2",confirmed=True),
    dict(action="calibrate",stage="ROUGH_1",confirmed=1),
    dict(action="calibrate",stage="ROUGH_1",confirmed=True,u_ops=10.),
    dict(action="write",stage="ROUGH_1",confirmed=True),
    dict(action="mode",mode="direct",confirmed=True),
    dict(action="mode",mode="legacy",confirmed=False),
    dict(action="mode",mode="default",confirmed=True),
])
def test_invalid_requests_cannot_write_or_move(cell,body):
    c=cell
    sent=joint(c)
    before=c.p.read_bytes()
    code,res=http(c.n,API,**body)
    assert code!=200 and not res["ok"] and not sent and not c.calls and c.p.read_bytes()==before


@pytest.mark.parametrize("stage", ["ROUGH_1","ROUGH_2","STORAGE_1"])
def test_real_http_start_lease_cancel_and_exclusion(cell,stage):
    c=cell
    sent=joint(c)
    before=c.p.read_bytes()
    result=c.post(API,"calibrate",stage=stage,confirmed=True)
    job=result["job"]
    assert sent[-1]["job"]==job and sent[-1]["action"]=="extrinsic" and sent[-1]["stage"]==stage
    ctl=c.n.station_controls
    assert ctl.active and ctl.pulse(job)["action"]=="extrinsic" and sent[-1]["action"]=="pulse"
    assert http(c.n,API,"mode",mode="legacy",confirmed=True)[0]==409
    ctl.cancel(job)
    assert sent[-1]["action"]=="cancel"
    ctl.receive(msg(job=job,kind="error",seq=1,error="中止"))
    assert not ctl.active and c.p.read_bytes()==before and not c.calls


def test_ops_status_reports_before_truth_and_clears_on_reset(tmp_path):
    n,_,ctl=front(tmp_path)
    last=dict(accepted=True,stage="ROUGH_2",true_pose=dict(x_mm=332.,y_mm=1182.,yaw_deg=-92.8),
              ops_before=dict(x_mm=377.,y_mm=1152.,yaw_deg=-89.3),dx_mm=-45.,dy_mm=30.,dyaw_deg=-3.5)
    ctl.receive_ops(msg(last_update=last))
    assert ctl.status()["last_ops"]==last
    ctl.receive_ops(msg(last_update={**last,"stage":"QR_SCAN"}))
    assert ctl.status(summary=True)["last_ops"]==last
    ctl.receive_ops(msg(last_update=None))
    assert ctl.status()["last_ops"] is None


@pytest.mark.parametrize("fault", ["none","disable","cancel","config","fit"])
def test_real_station_worker_only_commits_after_disable(tmp_path,monkeypatch,fault):
    n,out,b=back()
    n._poses_path=tmp_path/"workcell_poses.json"
    base=wc.update_file(n._poses_path,{"place_view":VIEW,KEY:{"old":True},"vendor":[4,5,6]})
    before=n._poses_path.read_bytes()
    n.get_logger=lambda:NS(error=lambda message:None)
    n._latest_base_diag=dict(lower_uptime_ms=1200)
    n.mission=NS(checkpoints=[NS(stage="ROUGH_1",x=.31,y=1.2,yaw_deg=-90.)])
    n._odometry=Reading(Pose(.2,.1,.22),(0.,0.,0.),time.monotonic())
    n.drive.prepare=n.drive.snapshot=n.drive.checkpoint_reached=lambda:None
    n.arm_executor=NS(_sent=False)
    n._read_arm_state=lambda:{}
    b.wait_arm=lambda **kw:n._odometry
    b.current="e"*32
    b.last_pulse=time.monotonic()
    b.pulse.set()
    def disable(on):
        assert not on and wc.read_doc(n._poses_path)[KEY]==base[KEY]
        if fault=="cancel": b.cancel.set()
        if fault=="config": wc.update_file(n._poses_path,dict(ground_layer1_z=22.))
        return fault!="disable","拒绝"
    n._set_base_motion=disable
    def calibrate(session):
        assert session==42
        b.enabled=True
        if fault=="fit": raise ValueError("超差")
        return example()
    monkeypatch.setattr(sb,"make_session",lambda *a,**kw:42)
    monkeypatch.setattr(sb,"load_workcell_poses",lambda *a,**kw:NS())
    monkeypatch.setattr(sb,"calibrate_camera",calibrate)
    monkeypatch.setattr(sb,"try_bus",lambda:open(n._poses_path.parent/"lease.tmp","wb"))
    b._worker(b.current,"ROUGH_1","extrinsic")
    doc=wc.read_doc(n._poses_path)
    assert not n._ops_corrector.history and not n._ops_corrector.initialized
    if fault=="none":
        assert out[-1]["kind"]=="done" and doc[MODE]=="direct", out
        assert doc[KEY]["u_ops"]==960. and "old" not in doc[KEY]
        assert any(isinstance(e,dict) and e.get("event",{}).get("type")=="camera_saved" for e in out)
    else:
        assert out[-1]["kind"]=="error" and doc[KEY]==base[KEY]
        assert {"disable":"运动禁用","cancel":"中止","config":"已变更","fit":"超差"}[fault] in out[-1]["error"], out
        if fault!="config": assert n._poses_path.read_bytes()==before
    assert doc["vendor"]==base["vendor"] and not b.current and not n._bench_busy
