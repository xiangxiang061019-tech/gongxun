"""Real HTTP handlers, mocked lower transport, renderer-independent persistence checks."""
from dataclasses import asdict
import cmath
import math
import time

import pytest
from r1_mission import workcell_config as wc
from r1_mission.arm_executor import load_workcell_poses
from r1_mission.below_grab import prepare_below
from r1_mission.speed_accuracy import FLAGS, R512
from r1_mission.camera_ops_extrinsic import KEY, MODE
from test_servo_tray import rig
from test_workcell_pick import cell, http
from test_camera_ops_http89 import setup, VIEW
from test_turntable_3d_http import setup_cell, at_view, BASE, frame, F, H, E


@pytest.mark.parametrize("idx",[1,2,3])
def test_trim_roundtrip_does_not_invalidate_legacy_or_direct(cell,idx):
    c=cell
    setup(c,old=True)
    before=wc.read_doc(c.p)
    files=[c.c,*c.store.paths.values()]
    saved=[p.read_bytes() for p in files]
    old=c.post("readiness")
    config=old["speed_accuracy"]
    assert all(config[key]==value for key,value in FLAGS.items())
    assert old["parking"]==dict(ROUGH=0.,STORAGE=0.)
    patch={"ring_trim":{str(idx):dict(dx_mm=-2.25,dr_deg=.47)},
           "arm_fast_profile":True,"ring_shift_reobserve":False,"fresh_window_s":.8}
    reply=c.post("hand_eye","save_accuracy",values=patch)
    assert not c.calls and all(p.read_bytes()==data for p,data in zip(files,saved))
    assert all(wc.read_doc(c.p)[k]==v for k,v in before.items() if k not in patch)
    after=c.post("readiness")
    assert after["camera_ops"]==old["camera_ops"] and after["hand_eye"]==old["hand_eye"]
    assert reply["speed_accuracy"]==after["speed_accuracy"] and after["lamps"]==old["lamps"]
    for layer in ("1","2"):
        for key in "123":
            one,two=(d["solutions"][layer][key] for d in (old,after))
            assert two["x"]-one["x"]==pytest.approx(-2.25 if int(key)==idx else 0.)
            assert two["r"]-one["r"]==pytest.approx(.47 if int(key)==idx else 0.)
    p=load_workcell_poses(c.p,calibration_path=c.c,live=c.n._static_read_arm_state())
    assert not p.ring_shift_reobserve and p.ring_trim==after["speed_accuracy"]["ring_trim"]
    assert all((getattr(p,k+"_speed"),getattr(p,k+"_accel"))==v for k,v in R512.items())
    assert wc.read_doc(c.p)[KEY]==before[KEY]
    c.post("hand_eye","save_accuracy",values=dict(arm_fast_profile=False))
    p=load_workcell_poses(c.p,calibration_path=c.c,live=c.n._static_read_arm_state())
    assert p.z_speed==before.get("z_speed",900)


@pytest.mark.parametrize("values", [dict(ring_trim={"3":{"dx_mm":15.1}}),
        dict(ring_trim={"3":{"dr_deg":-5.01}}),dict(arm_fast_profile=1),dict(hand_eye={}),
        dict(fresh_window_s=2.),dict(material_centroid_mm="29")])
def test_invalid_tuning_never_writes_or_moves(cell,values):
    before=cell.p.read_bytes()
    cell.refresh()
    code,reply=http(cell.n,"hand_eye","save_accuracy",values=values)
    assert code!=200 and not reply["ok"]
    assert not cell.calls and cell.p.read_bytes()==before


def test_busy_and_stop(cell):
    before=cell.p.read_bytes()
    cell.n.mission_status.running=True
    cell.refresh()
    code,_=http(cell.n,"hand_eye","save_accuracy",values=dict(lift_overlap=False))
    assert code!=200 and cell.p.read_bytes()==before and not cell.calls


@pytest.mark.parametrize("action",["test_place","test_pick"])
def test_panel_layer_two_uses_ground_in_direct_same_view(cell,action):
    c=cell
    setup(c)
    wc.update_file(c.p,{MODE:"direct","place_view":dict(VIEW,stack_z=VIEW["z"])})
    at_view(c,VIEW)
    switched=[]
    def switch(body):
        switched.append(body["mode"])
        c.n.vision_mode=body["mode"]
        return dict(ok=True,active_mode=body["mode"])
    c.n.set_vision_mode=switch
    c.post("ring_slot","outer_view")
    assert switched==["ring_station"] and not c.calls
    def rings():
        return dict(layer="rings",centres=sorted(wc.read_doc(c.p)["hand_eye_scan"]["ring_centers_px"]),
                    captured=time.monotonic(),stable=True,detected=True,partial=False)
    c.n._read_hand_rings=rings
    doc=c.post("readiness")
    first,second=[doc["solutions"][k]["2"] for k in ("1","2")]
    assert second["source"]=="二层外圈三环实测" and second["z"]==80.
    assert (first["x"],first["r"])==pytest.approx((second["x"],second["r"]))
    c.post("ring_slot",action,ring_id=2,tray_idx=0,stacked=True)
    assert (2,0,8000) in c.calls and (2,0,2000) not in c.calls


def test_unequal_views_do_not_use_outer(cell):
    setup(cell)
    wc.update_file(cell.p,{MODE:"direct"})
    cell.refresh()
    code,_=http(cell.n,"ring_slot","outer_view")
    assert code!=200 and not cell.calls


@pytest.mark.parametrize("abort",["", "verify", "estop", "settings_changed"])
def test_three_ring_save_is_atomic_and_raw_model_stays_bound(cell,abort):
    c=setup_cell(cell)
    at_view(c,BASE)
    c.n.lower_status["gripper"].update(pos=1809,moving=False,online=True,speed=0,rx_mono=time.monotonic())
    c.n.lower_status["gripper_cal"].update(open_raw=1809,closed_raw=2726)
    before=wc.read_doc(c.p)
    initial=c.p.read_bytes()
    expected=prepare_below(load_workcell_poses(c.p,calibration_path=c.c,
                            live=c.n._static_read_arm_state())).plane
    releases=[]
    service=c.n._call_service
    def transfer(client,req,**kw):
        if req.op==20 and req.axis==2 and c.axes["0"]["pos"]<10.:
            releases.append((c.axes["1"]["pos"],c.axes["2"]["pos"]))
        return service(client,req,**kw)
    c.n._call_service=transfer
    def read():
        assert c.n.vision_mode=="ring_station"
        c.refresh()
        if len(releases)==6 and abort=="settings_changed":
            wc.update_file(c.p,dict(vendor=[77]))
        return dict(frame(),detected=True,stable=True,captured=time.monotonic())
    def material():
        assert c.n.vision_mode=="material_pickup"
        c.refresh()
        if abort=="estop":
            c.n._pose_stop.set()
        x,r=releases[-1]
        # Centroid for an independent pinhole camera, slightly detuned seed.
        ray=cmath.rect(178.3+x,math.radians(r-90.+.38))-200.
        uv=960.+540j+F/(H-28.)*E*ray
        if abort=="verify" and len(releases)==5:
            uv+=13.
        return [dict(center_x=uv.real,center_y=uv.imag,captured=time.monotonic(),stable=True,color_id=3)]
    c.n._read_hand_rings=read
    c.n._pick_materials=material
    c.refresh()
    code,response=http(c.n,"hand_eye","calibrate_three_ring_drop",color=3,tray_idx=2)
    assert c.n._pose_owner is None and not c.n._mission_command_lock.locked()
    assert c.n.vision_mode=="idle"
    if abort:
        assert code!=200 and not response["ok"],response
        if abort=="settings_changed":
            assert wc.read_doc(c.p)==dict(before,vendor=[77])
        else:
            assert c.p.read_bytes()==initial
        if abort=="verify":
            assert "独立验放" in response["error"] and len(releases)==6
        return
    assert code==200 and len(releases)==6,response
    assert response["three_ring_drop"]["max_mm"]<.05
    assert response["hand_eye"]["L0_mm"]==pytest.approx(178.3,abs=.02)
    c.n._pick_materials=lambda:[]
    c.n._read_hand_rings=lambda:{}
    doc=c.post("readiness")
    assert doc["three_ring_drop"]==response["three_ring_drop"]
    after=load_workcell_poses(c.p,calibration_path=c.c,live=c.n._static_read_arm_state())
    assert after.hand_eye_scan==before["hand_eye_scan"] and prepare_below(after).plane==expected
    ref=after.hand_eye_reference
    assert len(ref["three_ring_drop"]["validation"])==3
    c.post("hand_eye","save_accuracy",values=dict(ring_trim={"3":{"dr_deg":.2}}))
    assert wc.read_doc(c.p)["hand_eye_reference"]==ref
