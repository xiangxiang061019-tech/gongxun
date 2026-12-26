"""Exercise real Web handlers / executor with simulated arm feedback only."""
from types import SimpleNamespace as NS
from pathlib import Path
import json
import threading
import time

import pytest

from r1_mission import workcell_config as wc
from r1_mission.arm_executor import ArmWorkcellExecutor, load_workcell_poses
from r1_ui import bridge_node as ui

ROWS = [dict(x=11.+j*12, r=-30.+j*30, work_z=18.+j*4, safe_z=60.+j*8) for j in range(3)]


@pytest.fixture
def rig(tmp_path, monkeypatch):
    config, path = tmp_path/"arm_calibration.json", tmp_path/"workcell_poses.json"
    monkeypatch.setattr(ui, "ARM_CAL_FILE", config)
    monkeypatch.setattr(ui, "WORKCELL_POSES_FILE", path)
    monkeypatch.setattr(wc, "DEFAULT_POSES_PATH", path)
    limits = {"0":dict(max_limit=130), "1":dict(max_limit=79),
              "2":dict(min_limit=-110, max_limit=165, rotate_min_z_mm=50)}
    wc.update_file(config, {"arm_limits":limits})
    doc = {k:dict(x=j, r=11*j, z=80+j, extra=True) for j,k in enumerate(wc.NAMES)}
    doc.update(ring_slots={"2":dict(x=22,r=45,work_z=16,safe_z=100)},
               tray_turntable=dict(enabled=True, servo_id=2,foo="keep"),
               tray_slots={str(j):dict(ROWS[0],custom=j) for j in range(3)},
               height_model=dict(use_parametric=True, tray_deck_height_mm=39),
               static_pick_tray=dict(tray_pose_taught=True, tray_x_mm=66),
               chassis_arm_servo=dict(tray_pose_taught=True,tray_x_mm=67),vendor=[2,3])
    wc.update_file(path, doc)
    n = object.__new__(ui.BridgeNode)
    n._lock, n._workcell_lock = threading.RLock(), threading.RLock()
    n._mission_command_lock, n._arm_track_io_lock = threading.Lock(), threading.Lock()
    n._pose_owner = n._arm_segment_token = n.mission_goal_handle = None
    n._pose_stop = threading.Event()
    n._arm_track_requests = {}
    n._saved_arm_cal, n._saved_gripper_cal = limits, {}
    n.mission_status = NS(running=False)
    n.diagnostic_values = dict(emergency_stop="False", actual_valid_mask="15",
                               actual_rpm_x10="0,0,0,0", wheel_rpm="0,0,0,0", status_age_s=".01")
    n.odom = NS(twist=NS(twist=NS(linear=NS(x=0,y=0),angular=NS(z=0))))
    n.arm_auto_home = NS(is_active=lambda:False)
    n._log = lambda *a: None
    n.arm_client = object()
    n._legacy_target_uv, n._legacy_kinematics = None, {}
    axes = {str(j):dict(homed=True,state_name="READY",moving=False,pos=v)
            for j,v in enumerate([20.,1.,-50.])}
    axes["2"]["rotate_min_z_mm"] = 50
    n.lower_status = {"arm":axes,"gripper":dict(moving=False,online=True),"gripper_cal":dict(captured_mask=7)}
    calls, speeds = [], []
    def refresh():
        n._mission_rx = n.odom_received_at = n.diagnostic_received_at = time.monotonic()
        for a in axes.values():
            a["rx_mono"] = n._mission_rx
    refresh()
    def svc(client, req, **kw):
        if req.op == 28:
            assert req.axis==2 and not n.tray_cal.is_active()
            speeds.append(req.speed)
            n._guard_tray()
        calls.append((req.op, req.axis, req.target_cmm))
        if req.op == 20 and req.axis in (0, 2):
            cal = n.lower_status["gripper_cal"]
            raw = ((cal.get("open_raw") or 1809) if req.axis == 2 else (cal.get("closed_raw") or 2726))
            n.lower_status["gripper"].update(pos=raw, moving=False, speed=0, rx_mono=time.monotonic())
        if req.op in (21,22):
            n.lower_status["gripper_cal"].update(active=req.op==21,torque_enabled=req.op==22,rx_mono=time.monotonic())
        if req.op == 2:
            if req.axis in (1,2):
                assert axes["0"]["pos"] >= 50
            axes[str(req.axis)].update(pos=req.target_cmm/100, target=req.target_cmm/100)
        refresh()
        return NS(success=True, message="ok")
    # Continuous simulated lower-board telemetry also runs during gripper dwell.
    read_status = n._read_servo_status
    def streaming():
        if calls and calls[-1][0] in (9, 20):
            refresh()
            n.lower_status["gripper"]["rx_mono"] = n._mission_rx
        return read_status()
    n._read_servo_status = streaming
    n._call_service = svc
    n._init_chassis_arm_servo()
    n._init_tray_cal()
    n.tray_cal._sleep = lambda s:None
    n.tray_cal._now = lambda:time.monotonic()
    return NS(n=n, p=path, c=config, axes=axes, calls=calls, doc=doc, refresh=refresh,
              speeds=speeds,send=lambda a,**kw:n.tray_command(dict(action=a,**kw)))


POSE = dict(x=26.4, r=-46., work_z=19., safe_z=72.)


def configured(rig, slots=(0,1,2)):
    wc.update_file(rig.p, {"tray_turntable":{"settle_s":.008}})
    rig.send("save_load_pose", **POSE)
    for j in slots:
        rig.send("set_slot", slot=j, pos=500+1100*j)


def test_independent_teach_preserves_unknown_fields(rig):
    n = rig.n
    wc.update_file(rig.p, {"tray_turntable":{"load_pose":{"z":85,"tag":4}}})
    original = rig.c.read_bytes()
    status = n.get_workcell_poses()
    tt = status["tray_turntable"]
    assert tt == status["poses"]["tray_turntable"] and tt["enabled"]
    assert tt["load_pose"]["safe_z"] == 75 and not tt["load_pose"]["saved"]
    for j in (1,0,2):
        before = rig.p.read_bytes()
        assert rig.send("select_slot",slot=j)["selected_tray_slot"] == j
        assert rig.p.read_bytes() == before
    rig.axes["0"].update(pos=85.)
    assert not rig.send("teach_load_safe_z")["tray_turntable"]["load_pose"]["saved"]
    rig.axes["0"].update(pos=20.)
    pose = rig.send("teach_load_pose")["tray_turntable"]["load_pose"]
    assert pose == dict(x=1.,r=-50.,work_z=20.,safe_z=75.,saved=True)
    rig.axes["0"].update(pos=100.)
    pose = rig.send("teach_load_safe_z")["tray_turntable"]["load_pose"]
    assert pose["safe_z"] == 75 and pose["work_z"] == 20
    configured(rig)
    after = wc.read_doc(rig.p)
    tt = after.pop("tray_turntable")
    assert tt["foo"] == "keep" and tt["load_pose"]["tag"] == 4 and tt["captured_mask"]==7
    assert after.pop("tray_work_z") == POSE["work_z"]
    assert after == {k:v for k,v in rig.doc.items() if k!="tray_turntable"}
    assert not rig.calls and rig.c.read_bytes()==original


@pytest.mark.parametrize("invalid",[
    {"x":79.01},{"x":-1},{"r":165.01},{"r":-111},{"safe_z":49.99},
    {"safe_z":81,"work_z":81.01},{"safe_z":130.01},{"work_z":-1},
    {"x":True},{"r":float("nan")},{"work_z":None}])
def test_soft_limits(rig,invalid):
    old = rig.p.read_bytes()
    with pytest.raises(ValueError):
        rig.send("save_load_pose", **(POSE|invalid))
    assert rig.p.read_bytes()==old and not rig.calls


def test_calibration_and_relock_before_linked_action(rig):
    n = rig.n
    configured(rig, ())
    rig.axes["0"].update(pos=80.)
    cal = lambda action, **kw:n.tray_cal_command(dict(action=action, **kw))
    cal("enter")
    assert rig.calls == [(10,0,2),(21,0,0),(26,0,0)]
    assert n._tray_lease is not None
    def sample(pos):
        rig.refresh()
        n.tray_cal.switched_at_mono=time.monotonic()-.2
        n.lower_status["gripper_cal"].update(current_raw=pos,rx_mono=time.monotonic(),torque_enabled=False)
    sample(65530)
    with pytest.raises(ValueError,match="跨零"):
        cal("capture_slot",slot=2)
    for j in (2,0,1):
        sample(600+1000*j)
        res=cal("capture_slot",slot=j)
        assert res["tray_turntable"]["captured_mask"] & (1<<j)
        assert res["slot_positions"][str(j)]==600+1000*j
    assert len(rig.calls)==3
    sample(400)
    assert cal("capture_base",step_deg=90,direction=1)["slot_positions"]=={"0":400,"1":1424,"2":2448}
    sample(1429)
    cal("capture_slot",slot=1)
    rig.send("set_slot",slot=0,pos=399)
    tt=cal("configure_indexing",step_deg=70,direction=-1)["tray_turntable"]
    assert tt["slot_positions"]=={"0":399,"1":1429,"2":2448} and tt["captured_mask"]==7
    assert tt["calibration_mode"]=="independent"
    rig.send("go_safe",slot=1)
    assert rig.calls[3:6]==[(22,0,0),(10,0,1),(28,2,1429)]
    assert not n.tray_cal.is_active() and n._tray_lease is None
    assert cal("clear")["tray_turntable"]["captured_mask"]==0
    with pytest.raises(ValueError,match="未标定"):
        rig.send("test_place",slot=1)


@pytest.mark.parametrize("which",["stale","offline","moving","fault","torque","io_error"])
def test_bad_encoder_no_success_mask(rig,which,monkeypatch):
    configured(rig, ())
    n=rig.n
    rig.axes["0"]["pos"]=80
    n.tray_cal_command({"action":"enter"})
    n.tray_cal.switched_at_mono=time.monotonic()-1
    n.lower_status["gripper_cal"].update(rx_mono=time.monotonic()-(.5 if which=="stale" else 0),
        current_raw=1688,torque_enabled=which=="torque")
    n.lower_status["gripper"].update(moving=which=="moving",online=which!="offline",err_status=which=="fault")
    if which=="io_error":
        def fail(*a):raise OSError("read only")
        monkeypatch.setattr(n.tray_cal,"_save_tray_config",fail)
    with pytest.raises((RuntimeError,OSError)):
        n.tray_cal_command(dict(action="capture_slot",slot=1))
    assert n.tray_cal.status()["captured_mask"]==n._tray().captured_mask==0
    n.tray_cal_command({"action":"exit"})
    assert rig.calls[-1]==(10,0,1)


@pytest.mark.parametrize("defect", [dict(pos=74.99),dict(moving=True),dict(homed=False),
    dict(state_name="MOVING"),dict(target=90),dict(rx_mono=-1),dict(fault=1)])
def test_no_direct_servo_if_unsafe(rig,defect):
    configured(rig)
    rig.axes["0"].update(pos=75.)
    rig.axes["0"].update(defect)
    for kwargs in (dict(pos=888),dict(slot=0)):
        with pytest.raises(RuntimeError):
            rig.send("move",**kwargs)
    with pytest.raises(ValueError):
        rig.n.arm_command(dict(op=28,axis=2,target_cmm=1600))
    with pytest.raises(ValueError):
        rig.n.arm_command(dict(op=10,axis=0,target_cmm=2))
    assert not rig.calls


def test_recheck_measured_height_and_runtime_limits(rig):
    configured(rig)
    real=rig.n._call_service
    def droop(client,req,**kw):
        res=real(client,req,**kw)
        rig.axes["0"].update(pos=74.99)
        return res
    rig.n._call_service=droop
    with pytest.raises(RuntimeError,match="实测 Z"):
        rig.send("test_place",slot=2)
    assert rig.calls==[(2,0,7500)]
    rig.axes["0"].update(pos=73.,target=73.)
    wc.update_file(rig.c,{"arm_limits":{"2":{"rotate_min_z_mm":74}}})
    with pytest.raises(RuntimeError):
        rig.send("move",slot=1)
    assert len(rig.calls)==1


@pytest.mark.parametrize("action",["go_safe","go_work","test_place","test_pick","preview","visual_place"])
def test_actions_exact_wire_order(rig,action):
    configured(rig)
    rig.send("set_speed",speed=912)
    if action in ("preview","visual_place"):
        rig.n._visual_tray(2,"go_safe" if action=="preview" else "test_place",threading.Event())
    else:
        rig.send(action,slot=2)
    expected=[(2,0,7500),(28,2,2700),(2,1,2640),(2,2,-4600)]
    if action not in ("go_safe","preview"):
        expected.append((2,0,1900))
    if action=="test_pick":
        expected.insert(0,(20,2,0))
        expected+=[(20,0,0),(2,0,7500)]
    if action in ("test_place","visual_place"):
        expected+=[(20,2,0),(2,0,7500)]
    assert rig.calls==expected and rig.speeds==[912]
    assert not rig.n._pose_owner


def test_station_precheck_and_height_priority(rig):
    configured(rig,(1,))
    tt=rig.n._tray()
    with pytest.raises(ValueError,match="未标定"):
        tt.require(rig.n._pose_limits())
    poses=load_workcell_poses(rig.p,calibration_path=rig.c)
    ex=ArmWorkcellExecutor(poses,rig.n._pose_send,rig.n._static_read_arm_state,
        rig.n._read_servo_status,read_tof_mm=lambda:80,now_fn=time.monotonic)
    poses.height_model.tof_enabled=True
    pose=ex._tray_slot_pose(1)
    assert vars(pose)==POSE|dict(stack_z=None,safe_z=75.)
    assert ex._resolve_z("tray", pose, use_tof=True)==19
    ex.tray_action(1,"test_place")
    assert rig.calls==[(2,0,7500),(28,2,1600),(2,1,2640),(2,2,-4600),(2,0,1900),(20,2,0),(2,0,7500)]
    configured(rig)
    assert rig.n._tray().require(rig.n._pose_limits()).work_z==19


def test_mask_without_ticks_and_unmarked_legacy_pose_blocked(rig):
    wc.update_file(rig.p,dict(tray_turntable=dict(captured_mask=7,load_pose={"x":8,"r":5,"z":75,"work_z":33})))
    tt=rig.n._tray()
    assert tt.captured_mask==0 and not tt.load_pose.saved
    with pytest.raises(ValueError):tt.require(rig.n._pose_limits(),())
    for k in (-1,.1,3,False):
        with pytest.raises(ValueError):rig.send("set_slot",slot=k,pos=300)
    with pytest.raises(ValueError):rig.send("set_slot",slot=0,pos=4096)
    assert not rig.calls


def test_late_device_timestamp_rejected(rig):
    configured(rig,())
    n=rig.n
    rig.axes["0"].update(pos=80)
    n.tray_cal_command({"action":"enter"})
    n.tray_cal.switched_at_mono=time.monotonic()-.22
    n.lower_status["gripper_cal"].update(current_raw=1750,rx_mono=time.monotonic(),position_age_ms=240)
    with pytest.raises(RuntimeError,match="遥测"):
        n.tray_cal_command(dict(action="capture_slot",slot=1))
    n.tray_cal_command({"action":"exit"})
    assert n._tray().captured_mask==0


def test_no_op28_on_unacknowledged_lock_and_retry_reselects_id2(rig):
    configured(rig)
    n=rig.n
    rig.axes["0"].update(pos=80)
    n.tray_cal_command({"action":"enter"})
    original=n._call_service
    def drop_ack(client,req,**kw):
        response=original(client,req,**kw)
        if req.op==22:n.lower_status["gripper_cal"]["torque_enabled"]=False
        return response
    n._call_service=drop_ack
    with pytest.raises(RuntimeError,match="锁力"):
        rig.send("go_safe",slot=1)
    assert rig.calls[-1]==(10,0,1) and all(c[0]!=28 for c in rig.calls)
    assert n.tray_cal.is_active() and n._tray_lease is not None
    n._call_service=original
    n.tray_cal_command({"action":"exit"})
    assert rig.calls[-3:]==[(10,0,2),(22,0,0),(10,0,1)]
    assert not n.tray_cal.is_active() and n._tray_lease is None


@pytest.mark.parametrize("cause",["mission","base","estop","segment","bench","homing","visual"])
def test_exclusive_access(rig,cause):
    configured(rig)
    n=rig.n
    if cause=="mission":n.mission_status.running=True
    if cause=="base":n.diagnostic_values["wheel_rpm"]="1,0,0,0"
    if cause=="estop":n._static_is_estop=lambda:True
    if cause=="segment":n._arm_segment_token=123
    if cause=="bench":n.station_controls=NS(active=True)
    if cause=="homing":n.arm_auto_home.is_active=lambda:True
    if cause=="visual":n.chassis_arm_servo.is_active=lambda:True
    with pytest.raises(RuntimeError):rig.send("test_place",slot=1)
    assert not rig.calls


def test_cancel_during_servo_settle_never_descends(rig):
    configured(rig)
    n=rig.n
    original=n._call_service
    cancel=threading.Event()
    def interrupt(client,req,**kw):
        result=original(client,req,**kw)
        if req.op==28:cancel.set()
        return result
    n._call_service=interrupt
    with pytest.raises(RuntimeError,match="user_stop"):
        n._visual_tray(0,"test_place",cancel)
    assert rig.calls==[(2,0,7500),(28,2,500)]
    assert n._pose_owner is None


def test_station_runtime_gate_before_first_arm_command(rig,monkeypatch):
    from r1_mission import mission_node as mission
    configured(rig,(0,1))
    old=mission.load_workcell_poses
    monkeypatch.setattr(mission,"load_workcell_poses",
                        lambda *a,**kw:old(*a,**kw,calibration_path=rig.c))
    calls=[]
    ex=NS(_sent={},move_to_travel=lambda:calls.append("travel"))
    task=NS(_wait_arm_window=lambda:None,_poses_path=rig.p,
            _read_arm_state=rig.n._static_read_arm_state,arm_executor=ex)
    with pytest.raises(ValueError,match="未标定"):
        mission.MissionNode._prepare_workcell(task,require_tray=True)
    assert calls==[]
    rig.send("set_slot",slot=2,pos=3000)
    mission.MissionNode._prepare_workcell(task,require_tray=True)
    assert calls==["travel"]
    wc.update_file(rig.p,{"tray_turntable":{"load_pose":{"saved":False}}})
    with pytest.raises(ValueError,match="示教"):
        mission.MissionNode._prepare_workcell(task,require_tray=True)
    assert calls==["travel"]


def test_visual_selected_slot_and_wrap_interlock(rig):
    configured(rig,(2,0))
    n=rig.n
    rig.send("select_slot",slot=2)
    runner=n.chassis_arm_servo
    runner.configure(align_turntable_first=False, require_ops=False)
    with pytest.raises(ValueError,match="未标定"):
        runner.start(mode="grab_all",color=4,grab_count=3)
    assert not runner.is_active() and not rig.calls
    with pytest.raises(ValueError):
        runner.start(mode="grab_all",color=4,grab_count=4)
    rig.send("set_slot",slot=1,pos=1600)
    runner.start_preview_tray()
    deadline=time.monotonic()+1
    while runner.is_active() and time.monotonic()<deadline:time.sleep(.01)
    assert runner.status()["reason"]=="preview_tray_ok", runner.status()["detail"]
    assert rig.calls[:2]==[(2,0,7500),(28,2,2700)]


def test_repeated_slot_not_cached_and_no_slot_does_not_rotate(rig):
    configured(rig)
    rig.send("go_safe")
    assert all(c[0]!=28 for c in rig.calls)
    rig.send("move",slot=0)
    rig.send("set_slot",slot=0,pos=520)
    rig.send("move",slot=0,speed=0)
    assert rig.calls[-2:]==[(28,2,500),(28,2,520)] and rig.speeds[-1]==0
