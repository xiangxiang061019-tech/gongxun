"""Production station -> four wheel plant -> simulated arm -> next real FastLeg."""
import math
from dataclasses import asdict
from types import SimpleNamespace as NS

import pytest

from r1_mission.camera_ops_extrinsic import KEY, active
from r1_mission.camera_station import calibrate_camera
from r1_mission.drive_plan import Pose, distance, wrap
from r1_mission.fast_route import plan_fast
from r1_mission.hand_eye import HandEye
from r1_mission.ring_assist import RingTarget
from r1_mission.station_calibration import FIXED
from r1_mission.station_nudge import MotionError, body_target, displacement
from r1_mission.workcell_geometry import preview
from test_camera_ops89 import Lens, VIEW
from test_ring_assist88 import scene88, attach, station, flight
from test_station_closed_loop import _node

NEXT = {"ROUGH_1":"STORAGE_1", "ROUGH_2":"STORAGE_2", "STORAGE_1":"RAW_PICK_2",
        "STORAGE_2":"RETURN_TO_START"}


def rig89(path, monkeypatch, stage="ROUGH_1", *, offset=(0.,0.,0.), drift=(0.,0.,0.),
          assist=False, align_only=False, delay=.2, phase=.035, angle=7.5, route=False):
    b = scene88(path)
    r, session, runner = attach(b, path, stage, delay=delay, phase=phase)
    lens = Lens(angle)
    b.lens = lens
    p = b.p
    p.place_view.x = 0.
    p.place_view.r = 90.
    pivot = (21., -20.) if assist else (0.,-35.)
    p.hand_eye = asdict(HandEye(*lens.pixel(*pivot),180.,2.5,-math.pi+math.radians(angle),1,125.))
    p.hand_eye_scan = dict(lens.scan, H_cam_mm=387., rot_rms_mm=.12, s_r=1,
                           u_O=p.hand_eye["u_O"], v_O=p.hand_eye["v_O"],
                           ring_centers_px=sorted(lens.observe(stage,station(stage))))
    p.camera_ops_extrinsic = lens.fit().document()
    p.visual_docs = {"turntable":p.visual_docs["turntable"]}
    # Prohibit any hidden reference load, legacy offset or XY calibration.
    legacy = b.store.load
    def load(layer, *args, **kw):
        assert layer == "turntable"
        return legacy(layer,*args,**kw)
    b.store.load = load
    b.store.offset = lambda name: (_ for _ in ()).throw(AssertionError(name))
    session.align_only = align_only
    if align_only:
        session.layer = r.layer = "rings"
        p.hand_eye = {}
        p.hand_eye_scan = {}
    session.view = dict(VIEW, z=p.place_view.stack_z if r.layer=="stacking" else p.place_view.z)
    r.true = body_target(r.nominal,*offset)
    r.drift = drift
    r.readings.clear()
    r.next_ops = r.time
    r.update_odom()
    r.captured = None
    r.min_true_clearance = r.field.clearance(r.true)
    def camera():
        points = sorted(lens.observe(stage, r.true, 1.36 if r.layer == "stacking" else 1.))
        partial = r.partial and not r.motion_log
        return dict(layer=r.layer,detected=not (partial or r.lost),stable=True,partial=partial,
                    centres=(points[1],) if partial else (() if r.lost else points),
                    stamp_ns=round(r.time*1.e9),captured=r.time)
    r.camera = camera
    n = _node(r,monkeypatch)
    n.arm_executor = b.arm
    n.drive.field = b.field
    n._active_align_only = align_only
    def update(stage,result):
        n._station_samples = r.readings[-16:]
        return n._on_station_visual_aligned(stage,result)
    session.update = update
    r.session, r.node = session, n
    def command(item,values):
        if any(values):
            assert session._lock is not None and b.grip["pos"] == 2401
            if session._ring_lock:
                assert b.axes["0"]["pos"] >= p.auto_safe_z and -.5 <= b.axes["1"]["pos"] <= 4.
                assert b.axes["1"]["target"] == 2.
            b.timeline.append(("drive", *values))
        r.command(item,values)
    session.motion._command = command
    if route:
        nxt = NEXT[stage]
        goal = station(nxt) if stage != "STORAGE_2" else Pose(.15,.15,math.pi/2)
        session.next_leg = plan_fast(None,b.field,r.nominal,goal,nxt,f429=True,speed_scale=.75)
    return b,r,session,runner


def run(r,runner):
    stage = r.stage
    batch = NS(batch_index=int(stage[-1]),rough_rings=(3,2,1),storage_rings=(3,2,1),
               stacked=stage=="STORAGE_2")
    if r.session.align_only:
        runner.run_align_only(stage)
        assert runner.place_ok == runner.grab_ok == 0
    else:
        rough = stage.startswith("ROUGH")
        (runner.run_rough_station if rough else runner.run_storage_station)(batch)
        assert (runner.place_ok,runner.grab_ok) == (3,3 if rough else 0)
    assert not any(r.vel_out) and not any(r.motor.sent) and r.min_true_clearance >= .004
    if r.session.next_leg:
        r.session.next_leg.validate(r.field,r.read().pose)


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("align_only,assist", [(False,False),(False,True),(True,False)])
def test_actual_fast_leg_and_arm_without_old_profiles(tmp_path,monkeypatch,stage,align_only,assist):
    b,r,s,runner = rig89(tmp_path,monkeypatch,stage,assist=assist,align_only=align_only,route=True)
    if not align_only:
        flight(b)
        assert all("error" not in row for row in preview(b.p,True,layout=b.field.layout).values())
    run(r,runner)
    updates = [e for e in r.trace if e["type"]=="ops_update"]
    assert len(updates)==1 and updates[0]["accepted"] and updates[0]["true_pose"]
    assert len([e for e in r.trace if e["type"]=="capture" and e["frames"]==3])==1
    assert updates[0]["steps"] == 0
    assert [e["type"] for e in r.trace].index("ops_update") < [e["type"] for e in r.trace].index("ring_departure")
    assert b.arm._position() == vars(b.p.travel)
    if assist:
        assert r.motion_log and all(v[1:] == (0.,0.) for _,v in r.motion_log)
        assert all(e["left_mm"]==0. for e in r.trace if e["type"]=="ring_shift")
        hits = [e for e in r.trace if e["type"]=="ring_target"]
        assert len(hits)==(6 if stage.startswith("ROUGH") else 3)
        assert all(hit["step_mm"]==0. and hit["reach"]=="direct" for hit in hits)
    else:
        assert not r.motion_log
    if not align_only:
        assert (2,0,9800 if stage=="STORAGE_2" else 2200) in b.calls


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("align_only", [True,False])
def test_parking_offset_not_baked_into_tf_and_safe_return(tmp_path,monkeypatch,stage,align_only):
    dock = station(stage)
    true = Pose(dock.x+.022,dock.y-.018,wrap(dock.yaw-math.radians(2.8)))
    b,r,s,runner = rig89(tmp_path,monkeypatch,stage,offset=displacement(dock,true),
                           drift=(45.,-30.,3.5),align_only=align_only,route=True)
    if not align_only:
        b.p.limits["x"]["max_limit"] = 125.
        b.p.hand_eye["L0_mm"] = 160.
    run(r,runner)
    ev, = [e for e in r.trace if e["type"]=="ops_update"]
    assert (ev["dx_mm"],ev["dy_mm"],ev["dyaw_deg"]) == pytest.approx((-45.,30.,-3.5),abs=.05)
    assert ev["true_pose"]["x_mm"] == pytest.approx(1000*true.x,abs=.05)
    assert ev["ops_before"]["y_mm"] == pytest.approx(1000*true.y-30.,abs=.05)
    assert ev["steps"] == 0 and len(r.corrector.history) == 1
    assert any(e["type"]=="move" and e["action"]=="收臂回发车窗口" for e in r.trace)
    assert distance(r.read().pose,dock) <= .015
    assert abs(displacement(r.read().pose,dock)[2]) <= 2.


@pytest.mark.parametrize("stage", FIXED)
def test_only_straight_when_it_suffices(tmp_path,monkeypatch,stage):
    b,r,s,runner = rig89(tmp_path,monkeypatch,stage,offset=(35.,2.,.5),align_only=True)
    run(r,runner)
    assert r.motion_log and all(v[1:]==(0.,0.) for _,v in r.motion_log)
    assert distance(r.nominal,r.read().pose)<.015


@pytest.mark.parametrize("stage", ["ROUGH_1","STORAGE_1"])
@pytest.mark.parametrize("reason", ["partial","heading","range"])
def test_coarse_only_and_recapture(tmp_path,monkeypatch,stage,reason):
    offset = {"partial":(40.,0.,0.),"heading":(18.,4.,8.9),"range":(0.,86.,0.)}[reason]
    b,r,s,runner=rig89(tmp_path,monkeypatch,stage,offset=offset)
    r.partial = reason == "partial"
    run(r,runner)
    ev, = [e for e in r.trace if e["type"]=="ops_update"]
    assert 1 <= ev["steps"] <= 2
    frames = [e for e in r.trace if e["type"]=="capture"]
    assert len(frames) == ev["steps"]+1 and not frames[-1]["partial"]
    assert min(frames[-1]["stamps_ns"]) > max(frames[0]["stamps_ns"])
    if r.partial:
        assert all(v[1:]==(0.,0.) for _,v in r.motion_log)
    assert len(r.corrector.history)==1


@pytest.mark.parametrize("phase,delay,angle", [(.005,.18,7.5),(.035,.2,-12.),(.045,.215,7.5)])
@pytest.mark.parametrize("stage", ["ROUGH_1","STORAGE_1"])
def test_four_stops_motor_commands_and_real_measurements(tmp_path,monkeypatch,phase,delay,angle,stage):
    b,r,s,_ = rig89(tmp_path,monkeypatch,stage,offset=(0.,35.,9.),angle=angle,delay=delay,phase=phase)
    b.p.camera_ops_extrinsic = None
    origin = r.true
    candidate = calibrate_camera(s)
    fixes = [e for e in r.trace if e["type"]=="camera_fix"]
    assert [e["point"] for e in fixes]==["P0","P1","P2","P3"]
    assert all(e["frames"]==5 for e in fixes)
    assert math.dist((candidate.u_ops,candidate.v_ops),b.lens.origin)/candidate.ppm < .5
    assert abs(candidate.theta_cam_deg-angle) < .1
    assert r.motion_log and all(vy==0 and not (vx and w) for _,(vx,vy,w) in r.motion_log)
    assert distance(r.true,origin) <= .005 and abs(displacement(origin,r.true)[2]) < .5
    assert r.min_true_clearance >= .004
    assert not r.corrector.history and not any(r.vel_out)
    assert b.p.camera_ops_extrinsic is None


@pytest.mark.parametrize("fault", ["grip","x","target","ops","cancel","field"])
def test_calibration_interlock_aborts_before_persistence(tmp_path,monkeypatch,fault):
    b,r,s,_=rig89(tmp_path,monkeypatch)
    prior = active(b.p)
    send = r.drive._command
    if fault == "field":
        r.field.permits = lambda *a:False
    def inject(item,values):
        send(item,values)
        if any(values):
            if fault=="grip": b.grip["pos"]=500
            if fault=="x": b.axes["1"]["moving"]=True
            if fault=="target": b.axes["2"]["target"]+=.01
            if fault=="ops": r.drive._read=lambda:None
            if fault=="cancel": r.block="operator stop"
    r.drive._command=inject
    with pytest.raises(RuntimeError):
        calibrate_camera(s)
    assert not any(r.vel_out) and not r.corrector.history and active(b.p)==prior
    assert not any(e["type"]=="camera_saved" for e in r.trace)


@pytest.mark.parametrize("allowed,offset", [(True,0.), (False,0.), (True,5.)])
def test_occluded_stack_only_with_valid_ops_fallback(tmp_path,monkeypatch,allowed,offset):
    b,r,s,runner=rig89(tmp_path,monkeypatch,"STORAGE_2",offset=(offset,0.,0.))
    r.lost=True
    s.allow_fallback=lambda:allowed
    if allowed and not offset:
        run(r,runner)
        assert any(e["type"]=="ops_fallback" for e in r.trace)
    else:
        with pytest.raises(RuntimeError):
            s.align_station()
    assert not r.corrector.history and not r.motion_log


@pytest.mark.parametrize("key", "xrz")
def test_bad_view_denied_by_flight_and_operation(tmp_path,monkeypatch,key):
    b,r,s,_ = rig89(tmp_path,monkeypatch)
    setattr(b.p.place_view,key,getattr(b.p.place_view,key)+.01)
    with pytest.raises(ValueError,match="重"):
        flight(b)
    with pytest.raises(ValueError,match="重"):
        s.align_station()
    assert not r.motion_log and not b.calls and not r.corrector.history


# Mission/bench adapters, including their real ownership and cleanup paths.
from contextlib import nullcontext
from dataclasses import replace
import json
import threading
from r1_mission import station_bench, mission_node, workcell_config
from test_align_only import tour, r1_tour, STAGES
from test_bench_health import setup_station
from test_station_closed_loop import VIEWS


@pytest.mark.parametrize("registered", [False, True])
def test_single_button_real_bench_without_legacy_anchor(setup_station,monkeypatch,registered):
    n,r,advance=setup_station
    from r1_mission.field_layout import default_layout, dynamic_field, locations
    layout=default_layout()
    r.field=n.drive.field=dynamic_field(layout)
    r.nominal=locations(layout)["ROUGH"]
    n.target.x,n.target.y=r.nominal.x,r.nominal.y
    n._mission_lock=threading.Lock()
    n._selection_busy=n._bench_busy=n._mission_start_pending=False
    n.state=0
    n.get_logger=lambda:NS(info=lambda _:None,error=lambda _:None)
    b=n._bench
    r._sent=False
    lens=Lens(-12.)
    monkeypatch.setitem(VIEWS["place_view"],"r",90.)
    r.poses["place_view"]["r"]=90.
    n._poses_path.write_text(json.dumps(r.poses),encoding="utf8")
    r.require_shift_gripper=lambda:None
    r.true=body_target(r.nominal,0.,35.,9.)
    n._ops_corrector.initialized=registered
    def camera():
        return dict(layer="rings",detected=True,stable=True,partial=False,
                    centres=sorted(lens.observe(r.stage,r.true)),captured=r.time,stamp_ns=round(r.time*1e9))
    r.camera=camera
    log=[]
    output=r.command
    def command(item,v):
        if any(v): log.append(v)
        output(item,v)
    r.command=command
    records=[]
    b._publish=lambda key,kind,**kw:records.append((kind,kw))
    station_bench.time.monotonic_ns=lambda:int(r.time*1e9)
    monkeypatch.setattr(station_bench,"try_bus",nullcontext)
    def thread(target,args,name,daemon):
        def start():
            b.receive(NS(data=json.dumps(dict(job=b.current,action="pulse",sent_ns=int(r.time*1e9)))))
            target(*args)
        return NS(start=start)
    monkeypatch.setattr(station_bench,"threading",NS(Thread=thread))
    advance(.3)
    assert b.anchor is None
    b.receive(NS(data=json.dumps(dict(job="b"*32,action="extrinsic",stage="ROUGH_1",
                                     sent_ns=int(r.time*1e9),confirmed=True))))
    assert records[0][0]=="accepted" and records[-1][0]=="done",records
    assert any(e["type"]=="camera_sweep" for e in r.trace) is (not registered)
    assert n.enabled==[True,False] and not n._bench_busy and b.anchor is None
    assert not any(r.vel_out) and log and all(v[1]==0. and not (v[0] and v[2]) for v in log)
    assert not r.corrector.history and n._ops_corrector.initialized==registered
    result=active(workcell_config.read_doc(n._poses_path))
    assert result.theta_cam_deg==pytest.approx(lens.angle,abs=.1)
    assert math.dist((result.u_ops,result.v_ops),lens.origin)/result.ppm<.5
    assert sum(e["type"]=="camera_saved" for e in r.trace)==1


def test_real_eight_stop_align_only_disk_and_telemetry(r1_tour,monkeypatch):
    t=r1_tour
    n,r=t.n,t.r
    n.drive.field=r.field  # MissionDrive.snapshot retains the validated field.
    monkeypatch.setattr(mission_node,"String",NS)
    lens=Lens()
    monkeypatch.setitem(VIEWS["place_view"],"r",90.)
    t.doc["place_view"]["r"]=90.
    t.doc[KEY]=replace(lens.fit(),calibrated_view_pose=t.doc["place_view"]).document()
    n._poses_path.write_text(json.dumps(t.doc),encoding="utf8")
    before=n._poses_path.read_bytes()
    legacy=n._station_store.load
    def load(layer,*args,**kw):
        assert layer=="turntable"
        return legacy(layer,*args,**kw)
    n._station_store.load=load
    original=r.camera
    def camera():
        if r.stage not in FIXED:
            return original()
        return dict(layer="rings",detected=True,stable=True,partial=False,calibrated=False,
                    centres=sorted(lens.observe(r.stage,r.true)),captured=r.time,stamp_ns=round(r.time*1e9))
    r.camera=camera
    sent=[]
    n.ops_cal_status_pub=NS(publish=lambda msg:sent.append(json.loads(msg.data)))
    n._publish_ops_calibration_status=lambda:mission_node.MissionNode._publish_ops_calibration_status(n)
    result=n._execute_mission(t.goal)
    assert result.success,(result.message,t.messages)
    assert [p["stage"] for p in t.legs]==list(STAGES)
    events=json.loads(t.report.read_text(encoding="utf8"))["station_events"]
    updates=[e for e in events if e["type"]=="ops_update"]
    assert [e["stage"] for e in updates]==list(FIXED)
    assert all(e["steps"]==0 and e["accepted"] and e["true_pose"] and e["ops_before"] for e in updates)
    assert not any(e["type"] in ("move","ring_shift") and e["stage"] in FIXED for e in events)
    assert len([e for e in events if e["type"]=="ring_departure"])==4
    assert sent[-1]["last_update"]["true_pose"]==updates[-1]["true_pose"]
    assert r.gripper_pos==2401 and not t.waits and r.arm_pose==t.doc["travel"]
    assert all(op==2 or (op,axis)==(20,2) for op,axis,_ in t.wire)
    assert n._poses_path.read_bytes()==before


@pytest.mark.parametrize("fault", ["angle","distance","blocked","ext","shift_view","wrong_stage"])
def test_direct_gates_before_any_arm_transfer(tmp_path,monkeypatch,fault):
    b,r,s,runner=rig89(tmp_path,monkeypatch)
    if fault in ("angle","distance"):
        s.ops_limits=(.15,12.)
        r.drift=(0.,0.,12.5) if fault=="angle" else (0.,156.,0.)
        r.readings.clear()
        r.next_ops=r.time
        r.update_odom()
    if fault=="blocked":
        r.field.permits=lambda *a:False
    if fault=="wrong_stage":
        r.node.target.stage="RAW_PICK_1"
    if fault in ("shift_view","ext"):
        camera=r.camera
        def change():
            if s._lock is not None:
                if fault=="ext": b.p.camera_ops_extrinsic={**b.p.camera_ops_extrinsic,"v_ops":999.}
                else: b.p.place_view.z+=.01
            return camera()
        r.camera=change
    with pytest.raises((ValueError,RuntimeError)):
        run(r,runner)
    assert not r.motion_log and not r.corrector.history
    assert not runner.place_ok and not runner.grab_ok and not any(r.vel_out)


def test_unreachable_at_nominal_fails_without_creep(tmp_path,monkeypatch):
    b,r,s,_=rig89(tmp_path,monkeypatch,offset=(40.,0.,0.))
    b.p.hand_eye["L0_mm"]=55.
    with pytest.raises(MotionError,match="粗调|粗拉回"):
        s.align_station()
    assert len([e for e in r.trace if e["type"]=="move"])<=2
    assert not r.corrector.history and not any(r.vel_out)


def test_transient_arm_recoil_waits_without_restarting_detector(tmp_path,monkeypatch):
    b,r,s,_=rig89(tmp_path,monkeypatch)
    original=s._position
    count=[]
    def jitter():
        sample=original()
        if s._lock is not None and r.captured and r.time>1.3 and len(count)<3:
            sample["2"]["pos"]+=.65
            count.append(r.time)
        return sample
    s._position=jitter
    out=s.align_station()
    assert len(count)==3 and out.steps==0
    assert sum(e.get("mode")=="ring_station" for e in r.trace)==1
    assert not r.motion_log and len(r.corrector.history)==1

@pytest.mark.parametrize("stage", ["ROUGH_1", "STORAGE_1"])
def test_first_calibration_swept_uncertainty_and_obstacle(tmp_path,monkeypatch,stage):
    from r1_mission.camera_station import check_local_sweep
    b,r,s,_=rig89(tmp_path,monkeypatch,stage,offset=(0.,35.,10.))
    nominal=s.nominal
    f=s.motion.field
    check_local_sweep(f,nominal)
    s.local_bench=True
    s._calibrating_camera=True
    for dx,dy,turn in [(0,0,0),(40,0,0),(0,0,8),(0,0,-8)]:
        s._limit(body_target(nominal,dx,dy,turn))
    for dx,dy,turn in [(40,7,0),(53,0,0),(0,0,10),(10,0,8)]:
        with pytest.raises(MotionError):
            s._limit(body_target(nominal,dx,dy,turn))
    s._calibrating_camera=False
    # A small obstacle outside the nominal static footprint, but inside a possible sweep.
    p=body_target(nominal,-30.,-190.,0.)
    f.boxes=[*f.boxes,(p.x,p.y,.004,.004)]
    assert f.clearance(nominal)>.004
    with pytest.raises(MotionError,match="首次标定"):
        calibrate_camera(s)
    assert not r.motion_log and not b.calls and not any(r.vel_out)


@pytest.mark.parametrize("action", ["extrinsic","preview"])
@pytest.mark.parametrize("dx,yaw", [(158.,0.), (0.,13.)])
def test_bench_does_not_replace_known_wrong_map_with_nominal(setup_station,action,dx,yaw):
    n,r,advance=setup_station
    b=n._bench
    b.nominal=r.nominal
    n._ops_corrector.reset_identity()
    before=n._ops_corrector.transform
    sample=NS(pose=body_target(r.nominal,dx,0.,yaw))
    with pytest.raises(MotionError,match="已有定位"):
        b._position(action,sample)
    assert n._ops_corrector.transform==before and not n.enabled and not any(r.vel_out)


@pytest.mark.parametrize("tamper", ["position","yaw","residual","points","legacy","drop_truth"])
def test_tf_commit_bound_to_three_actual_ground_points(tmp_path,monkeypatch,tamper):
    b,r,s,_=rig89(tmp_path,monkeypatch,"STORAGE_2",offset=(19.,0.,1.))
    changes=[]
    original=s.update
    def swap(stage,a):
        if tamper=="position": a=replace(a,true_pose=r.nominal)
        if tamper=="yaw": a=replace(a,true_pose=body_target(a.true_pose,yaw_deg=.5))
        if tamper=="residual": a=replace(a,xy_mm=a.xy_mm+.2)
        if tamper=="points": a=replace(a,ring_pixels=a.ring_pixels[::-1])
        if tamper=="legacy": b.p.camera_ops_mode="legacy"
        if tamper=="drop_truth": a=replace(a,true_pose=None)
        changes.append(tamper)
        return original(stage,a)
    s.update=swap
    with pytest.raises((RuntimeError, ValueError)):
        s.align_station()
    assert changes==[tamper] and not r.corrector.history and not any(r.vel_out)


@pytest.mark.parametrize("detail",["未见三个实心物料(候选=0，请确认三环已放好第一层物料)",
                                    "未见三个实心物料(候选=0，请确认三环已放好第一层物料)，二层尚未标定"])
def test_stack_empty_frozen_detector_diagnostic(tmp_path,monkeypatch,detail):
    b,r,s,runner=rig89(tmp_path,monkeypatch,"STORAGE_2")
    r.lost=True
    camera=r.camera
    r.camera=lambda:dict(camera(),detail=detail)
    s.allow_fallback=lambda:True
    run(r,runner)
    assert not r.corrector.history and not r.motion_log
    assert any(e["type"]=="ops_fallback" for e in r.trace)

def bind_rigid_odom(r):
    # Drift at arrival is (45,-30,3.5). Subsequent body increments belong
    # to the rotated odometry axes as well, even after a map TF update.
    start = r.true
    tx, ty, h = r.drift
    a = math.radians(h)
    c, s = math.cos(a), math.sin(a)
    update = r.update_odom
    def read():
        x,y = (r.true.x-start.x)*1000., (r.true.y-start.y)*1000.
        r.drift = tx+(c-1)*x-s*y, ty+s*x+(c-1)*y, h
        update()
    r.update_odom = read


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("length", [160.,175.,180.])
def test_parked_offset_drift_assist_then_mixed_departure(tmp_path,monkeypatch,stage,length):
    dock=station(stage)
    true=Pose(dock.x+.022,dock.y-.018,wrap(dock.yaw-math.radians(2.8)))
    b,r,s,runner=rig89(tmp_path,monkeypatch,stage,offset=displacement(dock,true),
                        drift=(45.,-30.,3.5),assist=True,route=True)
    bind_rigid_odom(r)
    b.p.hand_eye["L0_mm"]=length
    run(r,runner)
    update,=[e for e in r.trace if e["type"]=="ops_update"]
    assert update["accepted"] and update["steps"]==int(length==160. and stage.startswith("ROUGH"))
    shifts=[e for e in r.trace if e["type"]=="ring_shift"]
    assert shifts and all(e["left_mm"]==e["yaw_deg"]==0. for e in shifts)
    assert max(abs(e["measured"][0]) for e in shifts)<=200.
    assert distance(r.read().pose,r.true)*1000.<.5
    assert distance(r.true,dock)<=.015 and abs(displacement(dock,r.true)[2])<=2.
    if not update["steps"]:
        assert any(e.get("action")=="收臂回发车窗口" for e in r.trace)
    s.next_leg.validate(b.field,r.true)
    assert b.arm._position()==vars(b.p.travel)


@pytest.mark.parametrize("stage", FIXED)
def test_inconsistent_yaw_and_travel_axes_stop_before_grab(tmp_path,monkeypatch,stage):
    # Deliberately inject a heading bias without rotating the odometry
    # displacement. A single rigid TF cannot repair this inconsistent sensor.
    dock=station(stage)
    true=Pose(dock.x+.022,dock.y-.018,wrap(dock.yaw-math.radians(2.8)))
    b,r,s,runner=rig89(tmp_path,monkeypatch,stage,offset=displacement(dock,true),
                        drift=(45.,-30.,3.5),assist=True,route=True)
    # Add sustained encoder yaw drift during the straight leg. A static
    # 3.5 degree mounting bias alone may now be inside the 12 mm side gate.
    sample = r.drive._read
    def biased():
        item = sample()
        if r.motion_log:
            extra = min(3., (r.time-r.motion_log[0][0])*10.)
            item.pose = item.pose._replace(yaw=item.pose.yaw+math.radians(extra))
        return item
    r.drive._read = biased
    with pytest.raises(MotionError,match="横向或偏航残差过大"):
        run(r,runner)
    assert not runner.grab_ok and not any(r.vel_out)
    assert all(v[1:]==(0.,0.) for _,v in r.motion_log)

@pytest.mark.parametrize("bad",["missing","unbound","only_center","expired"])
def test_stack_requires_bound_scan_before_entering(tmp_path,monkeypatch,bad):
    b,r,s,_=rig89(tmp_path,monkeypatch,"STORAGE_2")
    if bad=="missing": b.p.hand_eye_scan={}
    if bad=="unbound": b.p.hand_eye_scan.pop("view_pose")
    if bad=="only_center": b.p.hand_eye_scan=dict(cx=950.,cy=548.)
    if bad=="expired": b.p.hand_eye_scan["view_pose"]["r"]+=.01
    with pytest.raises(ValueError,match="手眼|扫描"):
        flight(b)
    with pytest.raises(ValueError,match="手眼|扫描"):
        s.align_station()
    assert not r.motion_log and not b.calls and not r.corrector.history
