"""Layer 61. Real HTTP dispatcher, bridge callbacks and simulated ROS transports."""
from concurrent.futures import Future
from contextlib import nullcontext
import io
import json
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission.ops_settings import OpsCalibration, load_ops_calibration, save_ops_calibration, settings_path
from r1_mission import workcell_config as wc
from r1_ui import bridge_node as ui, ops_controls as oc
from test_servo_tray import rig
from test_workcell_pick import cell, http
from test_camera_ops_http89 import setup as camera_setup, joint


def dispatch(node,path,body=None):
    h = object.__new__(ui.Handler)
    h.bridge = node
    h.path = path if path.startswith("/") else "/api/control/"+path
    results = []
    h._send_json = lambda data,status=200:results.append((status,json.loads(json.dumps(data,allow_nan=False))))
    if body is None:
        h.do_GET()
    else:
        data = json.dumps(body).encode()
        h.rfile,h.headers = io.BytesIO(data),{"Content-Length":str(len(data))}
        h.do_POST()
    assert len(results)==1
    return results[0]


CFG = dict(ops_pos_scale=1.018,ops_mount_yaw_deg=2.46)
COMMANDS = (("ops_calibration",CFG),("ops_zero",{}),("motor",{"action":"reinit"}),
            ("motor",{"action":"position_scale","position_scale":1.02}),("ops",{"command":"STOP"}))


@pytest.fixture
def console(monkeypatch,tmp_path):
    monkeypatch.setenv("R1_CONFIG_HOME",str(tmp_path))
    n = object.__new__(ui.BridgeNode)
    n._lock,n._mission_command_lock = threading.RLock(),threading.Lock()
    n._pose_owner = n._arm_segment_token = n.mission_goal_handle = None
    n._gate_uptime,n._gate_epoch = None,0
    n._pose_stop = threading.Event()
    n.mission_status = NS(running=False,stage="IDLE")
    n._mission_rx = n.diagnostic_received_at = n.odom_received_at = 0.
    n.diagnostic_values = {}
    n.arm_auto_home = n.chassis_arm_servo = n.tray_cal = NS(is_active=lambda:False)
    n.layout_plan,n.planned_path,n.plan_revision = {},{},3
    c = NS(t=100.,fault=None,api=True,log=[],sent=[],invalidated=[],n=n,opframes=20,ms=7000)
    n.station_controls = NS(active=False,http=threading.Lock(),invalidate_origin=lambda:c.invalidated.append(c.t))
    n.get_logger = lambda:NS(warn=c.log.append)
    c.step = lambda dt:setattr(c,"t",c.t+dt)
    clock = c.clock = NS(monotonic=lambda:c.t,time=lambda:c.t+1800000000.,sleep=c.step)
    monkeypatch.setattr(ui,"time",clock)
    monkeypatch.setattr(oc,"try_bus",nullcontext)
    monkeypatch.setattr(oc,"MotorDebug",NS(Request=NS))
    monkeypatch.setattr(oc,"OpsCommand",NS(Request=NS))
    monkeypatch.setattr(oc,"threading",NS(Thread=lambda target,**kw:NS(start=target)))
    def diag(**kw):
        d = dict(serial_connected="True",flags="0x0038",motor_ready="True",emergency_stop="False",
                 safety_flags="0x00",wheel_rpm="0,0,0,0",actual_valid_mask="0x0f",status_age_s=".01",
                 lower_uptime_ms=str(c.ms),actual_rpm_x10="0,0,0,0",pose_valid="True",
                 ops_pose_frames=str(c.opframes),ops_sequence="128",pose_x_mm="2",pose_y_mm="3",yaw_mdeg="90000")
        d.update(kw)
        n._mission_rx = c.t
        n._on_diagnostics(NS(status=[NS(name="r1_base",values=[NS(key=k,value=v) for k,v in d.items()])]))
    def odom(v=0.,w=0.,stamp=None):
        t = c.t if stamp is None else stamp
        header = NS(stamp=NS(sec=int(t),nanosec=round(t%1*1e9)))
        n._on_odom(NS(header=header,twist=NS(twist=NS(linear=NS(x=v,y=0.),angular=NS(z=w)))))
    def ready(**kw):
        diag(**kw)
        odom()
        c.step(.125)
        odom()
    def send(req):
        action = getattr(req,"action",getattr(req,"command",None))
        c.sent.append((action,getattr(req,"position_scale",None),c.t))
        f = Future()
        f.set_result(NS(success=c.fault!=action,message="rejected" if c.fault==action else "frame queued"))
        return f
    c.diag,c.odom,c.ready = diag,odom,ready
    c.post = lambda path,body:dispatch(n,path,body)
    c.get = lambda:dispatch(n,"ops_calibration")[1]["ops_calibration"]
    n.motor_client = NS(service_is_ready=lambda:c.api,call_async=send)
    n.ops_client = NS(service_is_ready=lambda:c.api,call_async=send)
    c.restart = lambda:setattr(n,"ops_controls",oc.OpsControls(n,clock=clock))
    c.restart()
    c.tick = lambda:n.ops_controls.tick()
    return c


def test_startup_save_boots_and_status(console):
    c,n = console,console.n
    c.tick()
    assert not c.sent and c.get()["status"]=="pending"
    c.diag()
    c.odom()
    c.tick()
    c.step(.125)
    c.odom(stamp=100.)
    c.tick()
    assert not c.sent and not c.get()["idle"]
    c.odom()
    c.tick()
    c.tick()
    assert c.sent==[("position_scale",1.,c.t)]
    s = c.get()
    assert s["synced"] and s["synced_at"]==c.clock.time() and not s["hardware_readback"]
    assert s["trigger"]=="startup" and s["status"]=="queued" and not settings_path().exists()
    code,reply = c.post("ops_calibration",CFG)
    assert code==200 and reply["ok"] and reply["ops_calibration"]["synced"]
    assert load_ops_calibration().as_dict()==CFG and c.sent[-1]==("position_scale",1.018,c.t)
    assert c.invalidated==[c.t] and n.plan_revision==4 and n.layout_plan is n.planned_path is None
    c.ms = 9200
    c.ready()
    c.tick()
    assert len(c.sent)==2
    c.ms = 210
    c.diag()
    c.tick()
    assert len(c.sent)==2 and not c.get()["synced"]
    c.ready()
    c.tick()
    c.tick()
    assert c.get()["trigger"]=="reboot" and c.get()["synced"]
    assert len(c.invalidated)==2 and n.plan_revision==5
    c.diag(serial_connected="False")
    c.tick()
    assert not c.get()["synced"] and len(c.sent)==3
    c.ready()
    c.tick()
    assert c.get()["trigger"]=="reconnect"
    assert len(c.invalidated)==3 and n.plan_revision==6
    c.restart()
    c.tick()
    assert len(c.sent)==4
    c.ready()
    c.tick()
    assert c.get()["trigger"]=="startup"
    assert [p[:2] for p in c.sent]==[("position_scale",1.)]+[("position_scale",1.018)]*4


@pytest.mark.parametrize("bad",["demand","actual","mask","unsafe","nav","motion","estop","protect",
    "stale","old_odom","old_mission","run","goal","start","arm","job","segment","home","lease",
    "mission_lock","http_lock","disconnected","velocity","turn","gap","tx_unknown","timeout",
    "unsafe_feedback","base_stop","manual_axis","tracking","homing_axis"])
def test_busy_no_sync_save_or_maintenance(console,monkeypatch,bad):
    c,n = console,console.n
    save_ops_calibration(.998,1.)
    c.restart()
    file = settings_path()
    saved = file.read_bytes()
    values = dict(demand=dict(wheel_rpm="0,1,0,0"),actual=dict(actual_rpm_x10="11,0,0,0"),
                  mask=dict(actual_valid_mask="0x0e"),unsafe=dict(flags="0x0030"),nav=dict(flags="0x0078"),
                  motion=dict(flags="0x003a"),estop=dict(emergency_stop="True"),protect=dict(safety_flags="0x80"),
                  unsafe_feedback=dict(safety_flags="0x40"),base_stop=dict(safety_flags="0x20"),
                  stale=dict(status_age_s=".25"),disconnected=dict(serial_connected="False"),
                  tx_unknown=dict(wheel_rpm=""),timeout=dict(lower_uptime_ms="None"))
    c.ready(**values.get(bad,{}))
    if bad=="old_odom": c.step(.201)
    if bad=="gap": n.diagnostic_received_at-=.7
    if bad=="old_mission": n._mission_rx-=2.
    if bad=="run": n.mission_status.running=True
    if bad=="goal": n.mission_goal_handle=object()
    if bad=="start": n.mission_status.stage="SYNC_OPS"
    if bad=="arm": n._pose_owner=object()
    if bad=="job": n.station_controls.active=True
    if bad=="segment": n._arm_segment_token=1
    if bad=="home": n.arm_auto_home=NS(is_active=lambda:True)
    if bad=="manual_axis": n.lower_status={"arm":{"1":{"moving":True}}}
    if bad=="homing_axis": n.lower_status={"arm":{"2":{"home_active":True}}}
    if bad=="tracking": n._arm_track_requests={0:object()}
    if bad=="lease": monkeypatch.setattr(oc,"try_bus",lambda:None)
    if bad=="mission_lock": n._mission_command_lock.acquire()
    if bad=="http_lock": n.station_controls.http.acquire()
    if bad in ("velocity","turn"):
        c.step(.01)
        c.odom(.01 if bad=="velocity" else 0.,.046 if bad=="turn" else 0.)
    c.tick()
    for path,body in COMMANDS:
        code,out = c.post(path,body)
        assert code==409 and not out["ok"],(path,out)
    assert not c.sent and not c.invalidated and file.read_bytes()==saved
    assert not n.ops_controls.sending


@pytest.mark.parametrize("fault",["not_ready","position_scale","timeout","power_loss","estop"])
def test_save_failure_persists_retry_when_still(console,fault):
    c,n = console,console.n
    c.ready()
    c.api = fault!="not_ready"
    c.fault = fault
    wait = n._wait_event
    def process(*a):
        if fault=="power_loss":
            c.ms = 30
            c.diag()
        if fault=="estop": n.ops_controls.abort()
        return fault!="timeout" and wait(*a)
    n._wait_event = process
    code,reply = c.post("ops_calibration",CFG)
    if fault in ("power_loss","estop"):
        assert code==409 and not reply["ok"] and not settings_path().exists()
        assert not c.get()["synced"] and not c.invalidated
        n._wait_event, c.fault = wait, None
        if fault=="estop":
            # The frame that preceded the abort must not start the new
            # stationary window, even if redelivered at the same stamp.
            c.odom()
            c.step(.125)
            c.odom()
            c.tick()
            assert not c.get()["idle"] and len(c.sent)==1
        c.ready()
        c.tick()
        assert c.get()["synced"] and c.sent[-1][:2]==("position_scale",1.)
        return
    assert code==200 and reply["saved"] and not reply["ops_calibration"]["synced"]
    assert load_ops_calibration().as_dict()==CFG and c.get()["pending_reason"]
    n._wait_event,c.api,c.fault = wait,True,None
    count = len(c.sent)
    c.tick()
    assert len(c.sent)==count
    c.step(2.1)
    c.ready()
    c.tick()
    assert c.get()["synced"] and c.sent[-1][:2]==("position_scale",1.018)


@pytest.mark.parametrize("key,val",[("ops_pos_scale",True),("ops_pos_scale",.84999),
    ("ops_pos_scale",1.150001),("ops_mount_yaw_deg",8.1),("ops_mount_yaw_deg","2.46")])
def test_invalid_and_stale_form(console,key,val):
    c = console
    c.ready()
    assert c.post("ops_calibration",{**CFG,key:val})[0]==400
    assert c.post("ops_calibration",dict(CFG,expected=CFG))[0]==409
    for op in (15,18,"18","15"):
        code,reply = c.post("arm",dict(op=op))
        assert code==400 and "停稳" in reply["error"]
    for op in (15+256,18-256):
        assert c.post("arm",dict(op=op))[0]==400
    assert not c.sent and not settings_path().exists()


def test_existing_motor_action_and_limited_precision(console):
    c = console
    c.ready()
    assert c.post("ops_calibration",CFG)[0]==200
    assert c.post("motor",dict(action="position_scale",scale=1.01821))[0]==200
    assert c.sent[-1][:2]==("position_scale",1.0182)
    assert c.get()["wire_scale"]==1.018 and load_ops_calibration()==OpsCalibration(1.0182,2.46)
    assert c.post("motor",dict(action="position_scale",position_scale=1.014))[0]==200
    assert load_ops_calibration()==OpsCalibration(1.014,2.46)


@pytest.mark.parametrize("problem",["ok","stop_failed","start_failed","aborted","reboot","latency",
                                    "moving","no_frames","pose_invalid","old_odom","stale_diag"])
def test_zero_sequence_requires_post_start_telemetry(console,problem):
    c,n = console,console.n
    c.ready()
    c.post("ops_calibration",CFG)
    c.invalidated.clear()
    c.sent.clear()
    before = settings_path().read_bytes()
    c.fault = {"stop_failed":"STOP","start_failed":"START"}.get(problem)
    def sleep(dt):
        c.step(dt)
        if len(c.sent)==1:
            if problem=="aborted": n.ops_controls.abort()
            if problem=="moving": c.diag(wheel_rpm="0,0,0,-3")
            if problem=="reboot":
                c.ms = 2
                c.diag()
            if problem=="latency": c.step(.051)
            return
        if problem!="no_frames": c.opframes+=1
        if problem!="stale_diag":
            c.diag(pose_valid="False" if problem=="pose_invalid" else "True",
                   ops_sequence="1",pose_x_mm="0",pose_y_mm="0",yaw_mdeg="0")
        if problem!="old_odom": c.odom()
    c.clock.sleep = sleep
    code,out = c.post("ops_zero",{})
    stop_only = problem in ("stop_failed","aborted","reboot","latency","moving")
    assert [x[0] for x in c.sent]==(["STOP"] if stop_only else ["STOP","START"])
    if not stop_only:
        assert c.sent[1][2]-c.sent[0][2]==pytest.approx(.3)
    if problem=="ok":
        assert code==200 and out["ok"] and out["interval_ms"]==pytest.approx(300.)
        assert out["ops"]["ops_pose_frames"]==str(c.opframes) and out["ops"]["ops_sequence"]=="1"
        assert c.opframes>=26 and c.get()["idle"] and c.t-c.sent[1][2]>=.100
        assert out["ops"]["pose_x_mm"]=="0" and c.get()["synced"]
    else:
        assert code>=400 and not out["ok"]
    # A lost reply does not prove STOP never reached OPS.
    assert len(c.invalidated)==1 and n.layout_plan is n.planned_path is None
    assert settings_path().read_bytes()==before and not n._mission_command_lock.locked()


@pytest.mark.parametrize("flag,ready",[("0x00","True"),("0x04","False")])
def test_reinit_only_motor_recovery(console,flag,ready):
    c = console
    c.ready(motor_ready=ready,safety_flags=flag,flags="0x0028" if ready=="False" else "0x0038")
    assert c.get()["can_reinit"]
    if ready=="False":
        c.tick()
        assert c.post("ops_zero",{})[0]==409 and c.post("ops_calibration",CFG)[0]==409
    assert c.post("motor",dict(action="reinit"))[0]==200
    assert c.sent==[("reinit",None,c.t)] and not settings_path().exists()


@pytest.mark.parametrize("action",["test_place","test_pick"])
@pytest.mark.parametrize("stacked",[False,True])
def test_real_ring_trial_returns_to_same_view(cell,monkeypatch,action,stacked):
    c = cell
    wc.update_file(c.p,{"place_view":dict(z=86.,x=12.,r=36.,stack_z=112.)})
    c.post("ring_slot","save",ring_id=2,values=dict(x=27.,r=39.,work_z=33.,stack_z=106.,safe_z=118.))
    trace = []
    for method in ("place_tray_to_ring","pick_ring_to_tray","move_to_place_view"):
        orig = getattr(ui.ArmWorkcellExecutor,method)
        def record(self,*a,orig=orig,name=method,**kw):
            value = orig(self,*a,**kw)
            trace.append((name,kw["stacked"]))
            return value
        monkeypatch.setattr(ui.ArmWorkcellExecutor,method,record)
    c.post("ring_slot",action,ring_id=2,tray_idx=2,stacked=stacked)
    start = "place_tray_to_ring" if action=="test_place" else "pick_ring_to_tray"
    assert trace==[(start,stacked),("move_to_place_view",stacked)]
    assert [c.axes[str(j)]["pos"] for j in range(3)]==[112. if stacked else 86.,12.,36.]
    assert c.calls.count((28,2,2700))==1


@pytest.mark.parametrize("fail_at",["trial","return"])
def test_ring_trial_fails_closed(cell,monkeypatch,fail_at):
    c = cell
    c.post("ring_slot","save",ring_id=2,values=dict(x=27.,r=39.,work_z=33.,stack_z=106.,safe_z=118.))
    trace = []
    def event(name):
        trace.append(name)
        if fail_at==name:
            raise RuntimeError("test failure")
    cls = ui.ArmWorkcellExecutor
    monkeypatch.setattr(cls,"pick_ring_to_tray",lambda *a,**kw:event("trial"))
    monkeypatch.setattr(cls,"move_to_place_view",lambda *a,**kw:event("return"))
    monkeypatch.setattr(cls,"stop_issued_axes",lambda self:event("stop"))
    code,ans = http(c.n,"ring_slot","test_pick",ring_id=2,tray_idx=2,stacked=True)
    assert code==409 and "test failure" in ans["error"]
    assert trace==(["trial","stop"] if fail_at=="trial" else ["trial","return","stop"])


@pytest.mark.parametrize("stage,calibrated,confirmed,ok",[
    ("ROUGH_1",True,True,True),("STORAGE_1",True,True,True),
    ("ROUGH_1",False,True,False),("STORAGE_2",True,True,False),("ROUGH_2",True,True,False),
    ("RAW_PICK_1",True,True,False),("ROUGH_1",True,False,False)])
def test_static_mount_http_only_publishes_job(cell,stage,calibrated,confirmed,ok):
    c = cell
    sent = camera_setup(c) if calibrated else joint(c)
    c.refresh()
    before = c.p.read_bytes()
    code,res = dispatch(c.n,"/api/stations/run",dict(action="mount_yaw",stage=stage,confirmed=confirmed))
    assert (code==200) is ok and res["ok"] is ok
    assert c.p.read_bytes()==before and not c.calls
    if ok:
        assert len(sent)==1 and sent[0]["action"]=="mount_yaw" and sent[0]["job"]==res["job"]
        assert sent[0]["stage"]==stage and c.n.station_controls.active
        assert dispatch(c.n,"ops_calibration",CFG)[0]==409
        job,ctl = res["job"], c.n.station_controls
        event = dict(type="mount_yaw",stage=stage,measured_deg=2.46,frames=5,max_mm=.05,angle_deg=.01)
        ctl.receive(NS(data=json.dumps(dict(job=job,seq=1,kind="progress",event=event))))
        assert not ctl.pulse(job)["owned_measurement"]
        ctl.receive(NS(data=json.dumps(dict(job=job,seq=2,kind="done"))))
        assert not ctl.pulse("another client")["owned_measurement"]
        answer = ctl.pulse(job)
        assert answer["owned_measurement"] and answer["events"]==[event]
    else:
        assert not sent and not c.n.station_controls.active


@pytest.mark.parametrize("scale",[.85,1.,1.018,1.0185,1.1499,1.15])
def test_frozen_base_service_frame_and_segment_interlock(console,scale):
    """Pass requests to the pinned base service, with an in-memory transmit queue."""
    from r1_base.base_node import R1Base
    from r1_base.rk_protocol import build_arm_command_frame, build_ops_command_frame
    import struct
    c,n = console,console.n
    c.ready()
    queue = []
    base = object.__new__(R1Base)
    base.allow_debug_commands,base._serial = True,object()
    base._segment_session = None
    base._write_lock = threading.Lock()
    base._tx = NS(put_request=lambda data:queue.append(data) or True)
    def call(request):
        f = Future()
        if hasattr(request,"command"):
            result = base._ops_command(request,NS())
        else:
            if request.action=="position_scale":
                request.position_scale, = struct.unpack("<f",struct.pack("<f",request.position_scale))
            result = base._motor_debug(request,NS())
        f.set_result(result)
        return f
    n.motor_client.call_async = n.ops_client.call_async = call
    code,data = c.post("ops_calibration",dict(CFG,ops_pos_scale=scale))
    assert code==200 and data["ops_calibration"]["synced"]
    assert data["ops_calibration"]["message"]=="frame queued"
    cfg = load_ops_calibration()
    expected = build_arm_command_frame(0,18,0,round(cfg.wire_scale*1000))
    assert queue==[expected]
    assert c.post("motor",dict(action="reinit"))[0]==200
    assert queue[-1]==build_arm_command_frame(0,15,0,0)
    def sleep(dt):
        c.step(dt)
        if len(queue)==4:
            c.opframes+=1
            c.diag()
            c.odom()
    c.clock.sleep = sleep
    assert c.post("ops_zero",{})[0]==200
    assert queue[2:]==[build_ops_command_frame(0,k) for k in ("STOP","START")]
    base._segment_session = object()
    c.ready()
    before = settings_path().read_bytes()
    code,reply = c.post("ops_calibration",dict(CFG,ops_mount_yaw_deg=-7.))
    assert code==409 and "运动段执行中" in reply["error"]
    assert settings_path().read_bytes()==before and not c.get()["synced"]
    assert len(queue)==4


def test_failing_disk_requeues_original_and_leaves_no_partial(console,monkeypatch):
    c,n = console,console.n
    c.ready()
    assert c.post("ops_calibration",CFG)[0]==200
    file = settings_path()
    before = file.read_bytes()
    def fail_replace(path,target):
        assert target==file and wc.Path(path).parent==file.parent
        assert file.read_bytes()==before
        raise OSError("drive unavailable")
    monkeypatch.setattr(wc.os,"replace",fail_replace)
    code,out = c.post("ops_calibration",dict(CFG,ops_pos_scale=1.05))
    assert code==400 and not out["ok"] and file.read_bytes()==before and list(file.parent.iterdir())==[file]
    assert not c.get()["synced"] and not n._mission_command_lock.locked()
    c.tick()
    assert c.get()["synced"] and [row[1] for row in c.sent]==[1.018,1.05,1.018]


@pytest.mark.parametrize("event",["moving","abort","boot","http_busy","mission_start","busy_bus"])
def test_automatic_rechecks_after_worker_scheduled(console,monkeypatch,event):
    c,n = console,console.n
    c.ready()
    tasks = []
    monkeypatch.setattr(oc,"threading",NS(Thread=lambda target,**kw:NS(start=lambda:tasks.append(target))))
    c.tick()
    c.tick()
    assert not c.sent and len(tasks)==1
    if event=="moving": c.diag(flags="0x003a")
    if event=="abort": n.ops_controls.abort()
    if event=="boot":
        c.ms = 20
        c.diag()
    if event=="http_busy": n.station_controls.http.acquire()
    if event=="mission_start": n.mission_status.stage="SYNC_OPS"
    if event=="busy_bus": monkeypatch.setattr(oc,"try_bus",lambda:None)
    tasks[0]()
    assert not c.sent and not n.ops_controls.sending

@pytest.mark.parametrize("stream",["counter_continues","counter_resets","status_fallback"])
def test_zero_from_nonzero_pose_through_frozen_odom(console,stream):
    """Real ROS-free R1Base finite differencing across the origin change."""
    from r1_base.base_node import R1Base
    c,n = console,console.n
    base = object.__new__(R1Base)
    base.ops_x_sign=base.ops_y_sign=-1.
    base.ops_yaw_sign,base.ops_yaw_offset_deg=1.,90.
    base.odom_x_offset_m=base.odom_y_offset_m=0.
    base.twist_filter_alpha,base.maximum_pose_dt_s=.40,.50
    base._previous_pose = None
    base.get_clock = lambda:NS(now=lambda:NS(to_msg=lambda:c.t))
    base._apply_ops_pose(500.,-1000.,15.,c.t,sequence=501)
    c.ready()
    base._apply_ops_pose(500.,-1000.,15.,c.t,sequence=507)
    assert n.ops_controls.status()["idle"]
    samples = []
    def sleep(dt):
        c.step(dt)
        if len(c.sent)==1:
            c.diag(pose_valid="False",motion_blocker="OPS 定位未就绪")
            return
        count=len(samples)
        seq=508+count if stream=="counter_continues" else 1+count
        # The status fallback has no sequence counter.
        if stream=="status_fallback" and count==0:
            seq=None
        base._apply_ops_pose(0.,0.,0.,c.t,sequence=seq)
        pose,velocity,stamp=base._odom_sample
        c.opframes+=int(seq is not None)
        c.diag(pose_x_mm="0",pose_y_mm="0",yaw_mdeg="0")
        c.odom(v=velocity.vx,w=velocity.wz,stamp=stamp)
        samples.append((c.t,stamp,velocity.vx,velocity.wz))
    c.clock.sleep=sleep
    code,out=c.post("ops_zero",{})
    assert code==200 and out["ok"] and out["ops"]["pose_x_mm"]=="0",out
    assert [i[0] for i in c.sent]==["STOP","START"]
    assert samples[-1][1] > c.sent[1][2]+.100 and c.get()["idle"]
    if stream!="counter_resets":
        assert any(abs(v)>.3 for _,_,v,_ in samples)
    assert all(abs(v)<=.009 and abs(w)<=.045 for _,_,v,w in samples[-5:])


@pytest.mark.parametrize("fault",["abort","rpm","motion","duplicate","fault","boot","ownership"])
def test_zero_never_reports_success_after_stop_evidence_lost(console,fault):
    c,n=console,console.n
    c.ready()
    def sleep(dt):
        c.step(dt)
        if len(c.sent)<2:
            return
        c.opframes+=1
        if fault=="abort": n.ops_controls.abort()
        if fault=="ownership": n.mission_status.running=True
        if fault=="boot": c.ms=2
        c.diag(actual_rpm_x10="0,0,0,15" if fault=="rpm" else "0,0,0,0",
               safety_flags="0x04" if fault=="fault" else "0x00")
        c.odom(v=.25 if fault=="motion" else 0.,stamp=100.5 if fault=="duplicate" else None)
    c.clock.sleep=sleep
    code,out=c.post("ops_zero",{})
    assert code>=400 and not out["ok"]
    assert [row[0] for row in c.sent]==["STOP","START"] and len(c.invalidated)==1
