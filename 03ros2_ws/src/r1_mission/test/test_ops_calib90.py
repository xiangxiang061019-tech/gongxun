"""Layer 90 bench and mission acceptance. All clocks, sensors and drives are local."""
from contextlib import nullcontext
from dataclasses import replace
import json
import math
from types import SimpleNamespace as NS
import threading

import pytest

from r1_mission import camera_station, mission_node as mn, ops_startup, station_bench, workcell_config as wc
from r1_mission.arm_executor import ring_z_ready, ring_park_height
from r1_mission.camera_ops_extrinsic import KEY, register
from r1_mission.camera_station import check_local_sweep, mount_angle
from r1_mission.detour_route import BrakingMonitor
from r1_mission.drive_plan import Pose, distance, in_body, projected_extents, shell_yaw, wrap
from r1_mission.field_layout import LiveFieldCache, bind_mission, default_layout, dynamic_field, locations, standard_mission
from r1_mission.field_planning import preview
from r1_mission.mission_definition import ops_start
from r1_mission.mission_drive import MissionDrive, Reading
from r1_mission.ops_arc import stopping_clearance
from r1_mission.ops_calibration import OpsDriftCorrector
from r1_mission.ops_settings import OpsCalibration, load_ops_calibration, save_ops_calibration, settings_path
from r1_mission.segment_client import KINDS, make_upload
from r1_mission.station_calibration import CalibrationError, FIXED
from r1_mission.station_nudge import MotionError, body_target, turntable_clearance, turntable_limit_x
from test_align_only import STAGES, tour, r1_tour
from test_bench_health import setup_station
from test_camera_ops89 import Lens
from test_direct_station89 import rig89
from test_station_closed_loop import VIEWS, seed_config


@pytest.fixture(autouse=True)
def data_home(tmp_path, monkeypatch):
    monkeypatch.setenv("R1_CONFIG_HOME", str(tmp_path/"cfg"))


def test_persistent_defaults_and_atomicity(tmp_path, monkeypatch):
    path = settings_path()
    assert path == tmp_path/"cfg"/"r1_mission"/"ops_calibration.json"
    assert not path.exists() and load_ops_calibration() == OpsCalibration(1., 0.)
    assert not path.exists()
    cfg = save_ops_calibration(1.01817, 2.46)
    assert cfg.as_dict() == {"ops_pos_scale": 1.0182, "ops_mount_yaw_deg": 2.46}
    assert load_ops_calibration() == cfg and cfg.wire_scale == 1.018
    assert json.loads(path.read_text()) == cfg.as_dict()
    old = path.read_bytes()
    def refuse(a, b):
        assert path == b and wc.Path(a).parent == b.parent and path.read_bytes() == old
        assert json.loads(wc.Path(a).read_text()) == OpsCalibration(.95, -1.).as_dict()
        raise OSError("no space")
    monkeypatch.setattr(wc.os, "replace", refuse)
    with pytest.raises(OSError):
        save_ops_calibration(.95, -1.)
    assert path.read_bytes() == old and list(path.parent.iterdir()) == [path]


@pytest.mark.parametrize("k,a", [(.85, -8), (1.15, 8), (1.018, 2.46), (1.0005, 0)])
def test_ops_endpoints(k, a):
    import struct
    save_ops_calibration(k, a)
    cfg = load_ops_calibration()
    msg = cfg.request(NS)
    assert msg.action == "position_scale" and msg.position_scale == k
    assert cfg.wire_scale == round(struct.unpack("<f", struct.pack("<f", k))[0]*1000)/1000
    assert not cfg.snapshot()["hardware_readback"]


@pytest.mark.parametrize("k,a", [(.8499999,0), (1.150001,0), (1,-8.001), (1,8.00001),
    (True,2), (1,False), ("1",0), (1,None), (math.inf,0), (1,math.nan), (math.nan,2),
    (None,1), ([],0), (1,{}), (10**350,1)])
def test_fail_closed(k, a):
    cfg = save_ops_calibration(1.018, 2.46)
    with pytest.raises(ValueError):
        save_ops_calibration(k, a)
    assert load_ops_calibration() == cfg


@pytest.mark.parametrize("malformed", ["{", "[]", "{}", '{"ops_pos_scale":1.1}',
    '{"ops_pos_scale":1.0,"ops_mount_yaw_deg":NaN}', '{"ops_pos_scale":1.3,"ops_mount_yaw_deg":0}'])
def test_bad_disk_values_never_implicitly_reset(malformed):
    path = settings_path()
    path.parent.mkdir(parents=True)
    path.write_text(malformed, encoding="utf-8")
    with pytest.raises(ValueError):
        load_ops_calibration()
    assert path.read_text() == malformed


def live_layout():
    d = default_layout()
    d["docks"].update(rough_x_mm=316, storage_y_mm=2084)
    return d


@pytest.mark.parametrize("zone", [1,2])
@pytest.mark.parametrize("alpha", [2.5, 2.46, -2.5, 8., -8., 0.])
def test_mounted_routes(zone, alpha):
    d = live_layout()
    f = dynamic_field(d, ops_mount_yaw_deg=alpha)
    mission = bind_mission(standard_mission(), d)
    start = mission.start_zones[zone]
    bias = -.6 if zone == 1 else .45
    tf = OpsDriftCorrector().reset_to_start_zone(start, 90.+bias, ops_mount_yaw_deg=alpha)
    p = tf.apply(Pose(0., 0., math.radians(90.+bias)))
    assert p == pytest.approx((start.x, start.y, math.radians(90.+alpha)))
    assert math.degrees(shell_yaw(f, p.yaw)) == pytest.approx(90.)
    assert 1000*f.clearance(p) == pytest.approx(5., abs=1e-8)
    assert 1000*stopping_clearance(f, p, (0.,0.,0.), f429=True) == pytest.approx(5.)
    report, legs = preview(f, mission, zone, .75)
    assert report["ok"] and [leg.stage for leg in legs] == list(STAGES)
    assert report["minimum"]["mm"] == 5.
    assert [part.kind for part in legs[0].parts[:3]] == ["zone","line","turn"]
    assert [part.kind for part in legs[-1].parts[-3:]] == ["turn","reverse","zone"]
    legs[0].validate(f, p)
    with pytest.raises(ValueError, match="start outside"):
        legs[0].validate(f, p._replace(yaw=p.yaw+math.radians(2.001)))
    for leg in legs:
        leg.validate(f, leg.start)
        if abs(alpha) <= 2.5:
            assert not leg.detour
        for part in leg.parts:
            a, b = part.points
            if part.kind == "turn":
                assert a[:2] == b[:2] and (a.y > .30 or .30 < a.x < 2.10)
            if part.kind in ("line", "reverse"):
                forward, left = in_body(b.x-a.x, b.y-a.y, a.yaw)
                assert abs(left) < 1e-9
                assert (forward > 0.) == (part.kind == "line")
            if part in (*legs[0].parts[:2], *legs[-1].parts[-2:]):
                assert (a.yaw,b.yaw) == pytest.approx((p.yaw,p.yaw))
            if part.length > .4 and part.kind in ("line","reverse"):
                assert abs(math.sin(2*a.yaw)) < 1e-10
    assert legs[0].parts[2].points[1].yaw == 0.
    assert legs[-1].goal == pytest.approx(p)
    assert shell_yaw(f, legs[-1].parts[-1].points[1].yaw) == pytest.approx(math.pi/2)
    assert mission.start_zones[zone].yaw_deg == 90.
    if not alpha:
        legacy, old = preview(dynamic_field(d), mission, zone, .75)
        assert old == legs and legacy == report and ops_start(start,alpha) is start


@pytest.mark.parametrize("zone,bias", [(2,.32),(1,-.58)])
def test_forward_feedback_loop(zone, bias):
    """Propagate body-frame commands in a separate world and read back raw OPS.

    Each iteration tracks the uploaded interpolation plus the measured SE(2)
    residual. No reset to a checkpoint or sampled reference during propagation.
    The plant is ideal kinematics with a small initial odometry disturbance.
    """
    d, alpha = live_layout(), 2.5
    f = dynamic_field(d, ops_mount_yaw_deg=alpha)
    mission = bind_mission(standard_mission(), d)
    z = mission.start_zones[zone]
    tf = OpsDriftCorrector().reset_to_start_zone(z, 90.+bias, ops_mount_yaw_deg=alpha)
    actual = Pose(z.x+.0003, z.y+.0002, math.radians(90.+alpha))
    rotation = math.radians(alpha-bias)
    c, s = math.cos(rotation), math.sin(rotation)
    def read():
        dx,dy = actual.x-z.x,actual.y-z.y
        return Pose(c*dx+s*dy, -s*dx+c*dy, wrap(actual.yaw-rotation))
    _, legs = preview(f, mission, zone, 1.)
    stops = {}
    for index, leg in enumerate(legs):
        leg.validate(f, tf.apply(read()))
        packet = make_upload(leg, tf, index+1, 60.)
        tx,ty,angle = packet.map_from_odom
        assert (tx,ty,angle) == pytest.approx((z.x,z.y,rotation))
        for part in packet.parts:
            a,b = Pose(*part.start),Pose(*part.end)
            n = max(12, math.ceil(distance(a,b)/.01), math.ceil(abs(part.sweep)/.04))
            for j in range(1,n+1):
                m = tf.apply(read())
                dx = a.x + (b.x-a.x)*j/n - m.x
                dy = a.y + (b.y-a.y)*j/n - m.y
                dh = wrap(a.yaw + part.sweep*j/n - m.yaw)
                # Unit-step closed loop in metres and radians.
                vx,vy = in_body(dx,dy,m.yaw)
                if KINDS[part.kind] in ("line","reverse"):
                    assert abs(vy) < 1e-10
                h = actual.yaw
                actual = Pose(actual.x+math.cos(h)*vx-math.sin(h)*vy,
                              actual.y+math.sin(h)*vx+math.cos(h)*vy, wrap(h+dh))
                assert f.clearance(actual) >= .004-1e-9
        stops[leg.stage] = actual
        assert abs(wrap(actual.yaw-leg.goal.yaw)) < 1e-10
        assert distance(actual,leg.goal) < (.003 if index == 7 else 1e-10)
    assert list(stops) == list(STAGES)
    assert math.degrees(stops["QR_SCAN"].yaw) == pytest.approx(0.)
    assert math.degrees(stops["RAW_PICK_1"].yaw) == pytest.approx(90.)
    assert math.degrees(stops["ROUGH_1"].yaw) == pytest.approx(-90.)
    assert abs(math.degrees(stops["STORAGE_1"].yaw)) == pytest.approx(180.)
    assert math.degrees(actual.yaw)-alpha == pytest.approx(90., abs=1e-9)
    # Negative control. An uncorrected transform projects a 1.93 m east
    # traverse more than 84 mm north in this same physical frame.
    assert 1.93*math.sin(math.radians(alpha)) > .084


@pytest.mark.parametrize("alpha", [-8.,-2.46,0.,2.5,8.])
@pytest.mark.parametrize("stage", ["ROUGH","STORAGE"])
def test_real_local_sweep_and_true_obstruction(alpha, stage):
    d = live_layout()
    nominal = locations(d)[stage]
    base = dynamic_field(d)
    assert base.clearance(nominal)*1000 == pytest.approx(76.)
    # Reproduce the parent rejection at the extreme corner of its first box.
    old = min(base.clearance(body_target(nominal,x,y,h))
              for x in (-50,92) for y in (-26,66) for h in (-12,12))
    assert old < .004
    f = dynamic_field(d, ops_mount_yaw_deg=alpha)
    check_local_sweep(f, nominal)
    for x in (-30.,30.):
        for y in (-10.,30.):
            for h in (-6.,6.):
                p = body_target(nominal,x,y,h+alpha)
                for dx,dy,yaw in [(50.,6.,1.5),(-8.,-6.,-1.5),(0.,0.,9.5),(0.,0.,-9.5)]:
                    assert f.permits(p,body_target(p,dx,dy,yaw))
    q = body_target(nominal,45.,-168.,0.)
    f.boxes.append((q.x,q.y,.005,.005))
    assert f.clearance(camera_station.local_origin(f,nominal)) >= .004
    with pytest.raises(MotionError, match="首次标定"):
        check_local_sweep(f, nominal)
    with pytest.raises(MotionError):
        check_local_sweep(dynamic_field(d,(.145,.19),ops_mount_yaw_deg=alpha),nominal)


def test_cache_and_physical_projection():
    d = live_layout()
    origin = Pose(-.15,-.15,0.)
    grid = NS(data=bytes(540**2),header=NS(frame_id="map"),metadata=NS(
        size_x=540,size_y=540,resolution=.005,origin=NS(position=NS(z=0.),
        orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    cache = LiveFieldCache()
    initial = cache.resolve(d,(.145,.14),grid,origin)
    f = cache.resolve(d,(.145,.14),grid,origin,ops_mount_yaw_deg=2.5)
    assert f is not initial
    assert cache.resolve(d,(.145,.14),grid,origin,ops_mount_yaw_deg=2.5) is f
    for deg in [-180.,-92.5,-90.,0.,45.,90.,92.5,180.]:
        a = Pose(2.08,1.2,math.radians(deg))
        b = a._replace(yaw=wrap(a.yaw+math.radians(2.5)))
        assert projected_extents(f,b.yaw) == pytest.approx(projected_extents(initial,a.yaw))
        assert f.clearance(b) == pytest.approx(initial.clearance(a))
        assert f.braking_region(b,.25,.02).clearance(b) == pytest.approx(f.clearance(b))
        assert turntable_clearance(f,b) == pytest.approx(turntable_clearance(initial,a))
    assert turntable_limit_x(f) < turntable_limit_x(initial)
    assert turntable_limit_x(f,math.radians(92.5)) == pytest.approx(turntable_limit_x(initial))


@pytest.mark.parametrize("stage", ["ROUGH_1","STORAGE_1"])
@pytest.mark.parametrize("alpha", [-8.,-2.46,0.,2.46,8.])
def test_sign_from_five_frame_camera_geometry(stage,alpha):
    lens = Lens()
    ext = lens.fit()
    dock = locations(live_layout())[stage.split("_")[0]]
    real = body_target(dock,2.,-3.,alpha)
    fit = register(ext,stage,sorted(lens.observe(stage,real)),image_order=True)
    assert mount_angle(dock,fit) == pytest.approx(alpha,abs=.0001)
    if stage=="ROUGH_1" and alpha==2.46:
        assert math.degrees(fit.true_pose.yaw) == pytest.approx(-87.54,abs=1e-6)
    for bad in (replace(fit,max_mm=2.51),replace(fit,angle_deg=.36),
                replace(fit,true_pose=body_target(dock,yaw_deg=8.01)),
                replace(fit,true_pose=body_target(dock,yaw_deg=-8.01)),
                replace(fit,true_pose=body_target(dock,yaw_deg=math.nan))):
        with pytest.raises(CalibrationError):
            mount_angle(dock,bad)


@pytest.mark.parametrize("stage",["ROUGH_1","STORAGE_1"])
@pytest.mark.parametrize("case",["ok","unbound","partial","outside","tamper"])
def test_static_job_never_writes_chassis_or_tf(setup_station,monkeypatch,stage,case):
    n,r,advance = setup_station
    n._mission_lock = threading.Lock()
    n._selection_busy = n._bench_busy = n._mission_start_pending = False
    n.state, r._sent, r.stage, n.target.stage = 0, False, stage, stage
    n.get_logger = lambda:NS(info=lambda _:None,error=lambda _:None)
    layout = live_layout()
    r.field = n.drive.field = dynamic_field(layout)
    r.nominal = locations(layout)[stage.split("_")[0]]
    n.target.x,n.target.y,n.target.yaw_deg = *r.nominal[:2],math.degrees(r.nominal.yaw)
    lens = Lens()
    r.true = body_target(r.nominal, 0.,0.,8.2 if case=="outside" else 2.46)
    monkeypatch.setitem(VIEWS["place_view"], "r", 90.)
    view = r.poses["place_view"]
    view["r"] = 90.
    if case!="unbound":
        r.poses[KEY] = replace(lens.fit(),calibrated_view_pose=view).document()
    n._poses_path.write_text(json.dumps(r.poses),encoding="utf-8")
    r.require_shift_gripper = lambda:None
    def image():
        pts = sorted(lens.observe(stage,r.true))
        return dict(layer="rings",detected=True,stable=True,partial=case=="partial",
                    centres=pts[:1] if case=="partial" else pts,captured=r.time,
                    stamp_ns=round(r.time*1.e9))
    r.camera = image
    def forbidden(*a,**kw):
        raise AssertionError("static capture attempted a chassis command or TF commit")
    n.drive.output.publish = n._set_base_motion = n._on_station_visual_aligned = forbidden
    b = n._bench
    b.preview = b.enable = forbidden
    n._ops_corrector.initialized = False
    cfg = save_ops_calibration(1.018,-1.)
    trail=[]
    b._publish = lambda key,kind,**kw:trail.append((kind,kw))
    monkeypatch.setattr(station_bench.time,"monotonic_ns",lambda:int(r.time*1e9),raising=False)
    monkeypatch.setattr(station_bench,"try_bus",nullcontext)
    def thread(target,args,name,daemon):
        def start():
            b.receive(NS(data=json.dumps(dict(job=b.current,action="pulse",sent_ns=int(r.time*1e9)))))
            target(*args)
        return NS(start=start)
    monkeypatch.setattr(station_bench,"threading",NS(Thread=thread))
    if case=="tamper":
        old = camera_station.register
        def edited(*a,**kw):
            fit = old(*a,**kw)
            wc.update_file(n._poses_path,{KEY:{"ppm":2.46}})
            return fit
        monkeypatch.setattr(camera_station,"register",edited)
    advance(.30)
    b.receive(NS(data=json.dumps(dict(job="e"*32,action="mount_yaw",stage=stage,
                                     sent_ns=int(r.time*1e9),confirmed=True))))
    assert not n._bench_busy and not n._ops_corrector.history and not n._ops_corrector.initialized
    assert not any(r.vel_out) and load_ops_calibration()==cfg
    found = [x for x in r.trace if x.get("type")=="mount_yaw"]
    if case=="ok":
        assert trail[-1][0]=="done",trail
        assert len(found)==1 and found[0]["measured_deg"]==2.46 and found[0]["frames"]==5
        captures = [e for e in r.trace if e["type"]=="capture"]
        assert len(captures)==1 and len(set(captures[0]["stamps_ns"]))==5
    else:
        assert trail[-1][0]=="error" and not found,trail
        assert "chassis command" not in str(trail)


@pytest.mark.parametrize("travel,park", [(140.,140.6), (149.5,150.), (150.,150.)])
def test_align_only_eight_stations_force_rough_departure(r1_tour, tmp_path, monkeypatch, travel,park):
    t = r1_tour
    n,r = t.n,t.r
    wc.update_file(tmp_path/"arm_calibration.json", {"arm_limits":{"0":{"max_limit":150.}}})
    n.drive.field = r.field
    lens = Lens()
    for name,key,val in [("place_view","r",90.),("travel","z",travel)]:
        monkeypatch.setitem(VIEWS[name],key,val)
        t.doc[name][key] = val
    t.doc[KEY] = replace(lens.fit(),calibrated_view_pose=t.doc["place_view"]).document()
    n._poses_path.write_text(json.dumps(t.doc),encoding="utf-8")
    original,runcall = r.camera,n.drive.run
    def camera():
        if r.stage not in FIXED:
            return original()
        return dict(layer="rings",detected=True,stable=True,partial=False,calibrated=False,
                    centres=sorted(lens.observe(r.stage,r.true)),captured=r.time,stamp_ns=round(r.time*1e9))
    r.camera = camera
    def run(i,*args,**kw):
        out = runcall(i,*args,**kw)
        if kw["stage"]=="ROUGH_1":
            r.true = body_target(r.nominal,30.,0.,0.)
            r.advance(.4)
        return out
    n.drive.run = run
    history = []
    def axes():
        feedback = r.axis_feedback()
        if feedback["0"]["target"] == 150.:
            feedback["0"]["pos"] = 149.98
        if r.stage=="ROUGH_1" and any(r.vel_out):
            history.append((feedback["0"]["target"],feedback["0"]["pos"],feedback["1"]["pos"]))
        return feedback
    n._read_arm_state = n.arm_executor._read_arm_state = axes
    result = n._execute_mission(t.goal)
    assert result.success,(result.message,t.messages)
    assert [p["stage"] for p in t.legs]==list(STAGES)
    events = json.loads(t.report.read_text(encoding="utf-8"))["station_events"]
    assert any(e.get("action")=="离站直行回发车窗口" and e["stage"]=="ROUGH_1" for e in events)
    assert history and all((z,live,x)==(travel,149.98 if travel==150. else travel,2.)
                           for z,live,x in history)
    assert all(op==2 or (op,axis)==(20,2) for op,axis,_ in t.wire)
    p = n._workcell_poses
    assert ring_park_height(p)==pytest.approx(park)
    n._active_align_only = True
    n._arm_stop_reason = lambda:""
    p.place_view.stack_z = 120.
    for h in (park,120.):
        assert n._send_arm_cmd(2,0,round(h*100))[0]
    before = t.wire[:]
    for action in [(2,0,6999),(2,0,11234),(2,0,round(park*100)-1),(20,1,0),(9,0,1051),(28,0,0)]:
        with pytest.raises(mn.DriveError):
            n._send_arm_cmd(*action)
    assert t.wire==before


@pytest.mark.parametrize("floor,target,live,ok",[
    (150.,150.,149.98,True), (150.,150.,149.75,True),
    (150.,150.,149.749,False), (150.,150.,148.5,False),
    (150.,149.99,150.,False), (140.,140.6,140.55,True),
    (70.,70.,69.99,False), (70.,70.,70.,True)])
def test_z_feedback_target_and_floor(tmp_path,monkeypatch,floor,target,live,ok):
    b,r,s,_ = rig89(tmp_path,monkeypatch,align_only=True)
    b.p.limits["z"].update(max_limit=150.,safe=70.)
    b.p.auto_safe_z = floor
    b.axes["0"].update(pos=live,target=target)
    b.axes["1"].update(pos=2.,target=2.)  # Already parked at the L92 buffer
    assert ring_z_ready(b.p,live,target) is ok
    s._lock_view({k:b.axes[str(i)]["target"] for i,k in enumerate("zxr")})
    s._ring_lock = True
    if ok:
        assert not s._arm_check(moving=True)
        assert b.arm.park_for_ring_shift()["z"]==target
        assert not any(row[:3]==("arm",2,0) for row in b.timeline)
    else:
        with pytest.raises(MotionError):
            s._arm_check(moving=True)
        if target>=floor:
            with pytest.raises(RuntimeError,match="安全 Z"):
                b.arm.park_for_ring_shift()
            assert not b.timeline
        else:
            assert b.arm.park_for_ring_shift()["z"]==floor
            assert b.timeline[0]==("arm",2,0,round(floor*100))


@pytest.mark.parametrize("floor,park",[(140.,140.6),(149.5,150.),(150.,150.)])
def test_z_lift_when_view_below_floor(tmp_path,monkeypatch,floor,park):
    b,r,s,_ = rig89(tmp_path,monkeypatch,align_only=True)
    b.p.limits["z"].update(max_limit=150.,safe=70.)
    b.p.auto_safe_z = floor
    b.axes["0"].update(pos=100.,target=100.)
    b.axes["1"].update(pos=22.,target=22.)
    assert b.arm.park_for_ring_shift()["z"]==park
    assert b.timeline[:2]==[("arm",2,0,round(park*100)),("arm",2,1,200)]


def stopped_diag():
    return dict(serial_connected="True",pose_valid="True",motor_ready="True",emergency_stop="False",
                flags="0x0038",safety_flags="0x00",actual_valid_mask="0x0f",status_age_s=".012",
                wheel_rpm="0,0,0,0",actual_rpm_x10="0,0,0,0",lower_uptime_ms="36000")


@pytest.mark.parametrize("zone,alpha,bias", [(1,2.46,-.4),(2,2.5,.38),(2,-2.46,.52),(2,0.,-.2)])
def test_mission_preflight_sync_precedes_heading_and_upload(tour,monkeypatch,zone,alpha,bias):
    t,n,r = tour,tour.n,tour.r
    t.params["station_align_only"] = False
    t.goal.request.start_zone = zone
    cfg = save_ops_calibration(1.018,alpha)
    n.ops_local_origin = n.drive.ops_fast_route = n._mission_start_pending = True
    n.mission = bind_mission(standard_mission(),live_layout())
    n._ops_request_type = NS
    n._ops_boot,n.ops_reset_ros_yaw_deg = 0,90.
    n._latest_base_diag = stopped_diag()
    n._last_odom_stamp = None
    n.stage = "IDLE"
    n.odom_frame,n.base_frame = "odom","base_link"
    n._station_samples = ()
    n.drive._motion_stopped = MissionDrive._motion_stopped
    n.drive.network,n.drive.ops_qr_reverse_speed = None,0.
    n.drive.segment_client = NS(_token=0)
    n.drive.snapshot = lambda:dynamic_field(live_layout(),ops_mount_yaw_deg=n.drive.ops_mount_yaw_deg)
    n.drive.plan_leg = lambda *a,**kw:MissionDrive.plan_leg(n.drive,*a,**kw)
    n._plan_route = lambda *a,**kw:mn.MissionNode._plan_route(n,*a,**kw)
    n._drive_stop_reason = lambda:mn.MissionNode._drive_stop_reason(n)
    calls = []
    clock = NS(monotonic=lambda:r.time,time=lambda:1700000000.+r.time)
    monkeypatch.setattr(mn,"synchronize",lambda node,cfg:ops_startup.synchronize(node,cfg,clock=clock))
    monkeypatch.setattr(mn,"try_bus",nullcontext)
    def tick(dt):
        r.advance(dt)
        theta = math.radians(90.+bias)/2.
        header = NS(frame_id="odom",stamp=NS(sec=int(r.time),nanosec=round(r.time%1*1e9)))
        pose = NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=math.sin(theta),w=math.cos(theta)))
        n._dock_diag_at = r.time
        n._on_odom(NS(header=header,child_frame_id="base_link",pose=NS(pose=pose),
                      twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))))
        return True
    n._wait_cancelable = tick
    def send(req):
        assert n.stage=="SYNC_OPS" and n.state==mn.STATE_SELECTED and not n._start_samples
        assert req.action=="position_scale" and req.position_scale==cfg.ops_pos_scale
        calls.append(("op18",r.time))
        return NS(result=lambda:NS(success=True,message="frame queued"))
    n._ops_scale_client = NS(wait_for_service=lambda **kw:True,call_async=send)
    def departure():
        assert n.stage=="STARTING" and not n._start_samples
        assert r.time-calls[-1][1]>=.1
        calls.append(("post",r.time))
        return (replace(n._odometry,pose=n._segment_transform().apply(n._odometry.pose)),)
    n.drive.departure_pose = departure
    n._prepare_plain_travel = lambda:[tick(.02) for _ in range(16)]
    def execute(handle,request,result,sequence):
        calls.append(("leg0",r.time))
        assert all(x.stamp>calls[-2][1] for x in n._start_samples)
        assert len(n._legs)==8 and n._legs[0].stage=="QR_SCAN"
        transform = n._segment_transform()
        current = transform.apply(n._odometry.pose)
        n._legs[0].validate(n.drive.snapshot(),current)
        assert math.degrees(current.yaw)==pytest.approx(90.+alpha)
        assert n._legs[-1].goal==pytest.approx(current)
        packet = make_upload(n._legs[0],transform,3,60.)
        assert math.degrees(packet.map_from_odom[2])==pytest.approx(alpha-bias)
        assert sequence[-1].yaw_deg==90.+alpha
        result.success = True
        n.state = mn.STATE_COMPLETED
        return result
    n._execute_sequence = execute
    tick(.02)
    for attempt in range(2):
        n._mission_start_pending = True
        result = n._execute_with_bus(t.goal)
        assert result.success,(result.message,t.messages)
        report = json.loads(t.report.read_text(encoding="utf-8"))["config_snapshot"]
        op = report["ops_calibration"]
        assert op["status"]=="queued" and op["fresh_odom_ms"]>=100.
        assert op["ops_pos_scale"]==op["wire_scale"]==1.018 and not op["hardware_readback"]
        assert op["ops_mount_yaw_deg"]==alpha and op["lower_uptime_ms"]==36000
        assert report["start_heading"]["bias_deg"]==pytest.approx(bias)
        assert report["start_heading"]["sample_count"]==16 and not n._mission_start_pending
        assert [x for x,_ in calls]==["op18","post","leg0"]*(attempt+1)


@pytest.mark.parametrize("problem",["active","stale","bad_feedback","bad_link","wheel","token","velocity",
    "transient","cancel","estop","service","timeout","rejected","no_new","power_cycle","lease"])
def test_sync_failure_never_starts_leg(tour,monkeypatch,problem):
    t,n,r = tour,tour.n,tour.r
    n._mission_start_pending = True
    n._latest_base_diag = d = stopped_diag()
    n._dock_diag_at,n._ops_boot,n._ops_request_type = r.time,0,NS
    n.drive.segment_client = NS(_token=int(problem=="token"))
    n._odometry = Reading(Pose(0.,0.,math.pi/2),(.1 if problem=="velocity" else 0.,0.,0.),r.time)
    if problem=="active": d["flags"]="0x0078"
    if problem=="stale": n._dock_diag_at -= .61
    if problem=="bad_feedback": d["actual_valid_mask"]="0x0e"
    if problem=="bad_link": d["serial_connected"]="False"
    if problem=="wheel": d["actual_rpm_x10"]="0,-11,0,0"
    if problem=="estop": d["emergency_stop"]="True"
    sent,canceled = [],[]
    def send(req):
        sent.append(req.action)
        return NS(result=lambda:NS(success=problem!="rejected",message="test"),
                  cancel=lambda:canceled.append(True))
    n._ops_scale_client = NS(wait_for_service=lambda **kw:problem!="service",call_async=send)
    n._wait_future = lambda *a: problem!="timeout"
    def tick(dt):
        r.advance(dt)
        n._dock_diag_at = r.time
        if problem=="transient": n._ops_unsettled_at = r.time
        if not sent or problem!="no_new":
            n._odometry = replace(n._odometry,stamp=r.time)
        if sent and problem=="power_cycle":
            n._ops_boot += 1
        return problem!="cancel"
    n._wait_cancelable = tick
    clock = NS(monotonic=lambda:r.time,time=lambda:r.time+1700000000.)
    monkeypatch.setattr(mn,"synchronize",lambda node,cfg:ops_startup.synchronize(node,cfg,clock=clock))
    monkeypatch.setattr(mn,"try_bus", (lambda:None) if problem=="lease" else nullcontext)
    n._execute_sequence = lambda *a:pytest.fail("leg after failed sync")
    result = n._execute_with_bus(t.goal)
    assert not result.success and not t.legs and not t.wire and not n._mission_start_pending
    assert sent==(["position_scale"] if problem in {"power_cycle","timeout","rejected","no_new"} else [])
    assert bool(canceled)==(problem=="timeout")
    if problem!="lease":
        report = json.loads(t.report.read_text(encoding="utf-8"))
        assert report["config_snapshot"]["ops_calibration"]["status"]=="failed"
        assert "start_heading" not in report["config_snapshot"]


@pytest.mark.parametrize("zone",[1,2])
@pytest.mark.parametrize("bottom",[260.,290.,300.,301.,319.,320.,385.])
def test_editable_scan_y_never_pivots_inside_zone(zone,bottom):
    d = live_layout()
    d["docks"]["bottom_y_mm"] = bottom
    # Force the first raw corner towards the right-hand box too.
    d["docks"]["raw_x_mm"] = 2120.
    field = dynamic_field(d,ops_mount_yaw_deg=2.5)
    report,legs = preview(field,bind_mission(standard_mission(),d),zone,.75)
    assert report["ok"],report
    assert len(legs)==8 and legs[0].goal.y==pytest.approx(bottom/1000)
    assert legs[0].parts[2].points[0].y>=.32
    assert legs[-1].parts[-3].points[0].y>=.32
    for leg in legs:
        BrakingMonitor(field).check(leg)
        for p in leg.parts:
            a,b = p.points
            if p.kind=="turn":
                assert a[:2]==b[:2] and (a.y>.30 or .30<a.x<2.10)
            if p.kind=="slide":
                assert p.length<=.16000001

@pytest.mark.parametrize("fault",["rollback","disconnect","bad_time"])
def test_odom_origin_changes_at_idle_boundary(fault):
    clears = []
    node = NS(_ops_lock=threading.Lock(),_ops_boot=0,_ops_synced_boot=0,stage="DRIVING",
              _bench=NS(invalidate=lambda:clears.append(1)),recorder=NS(active=False),
              _ops_corrector=NS(initialized=True,history=[1]), _last_absolute_ops=1,
              _planned_path=1,_planned_zone=2,_legs=[1],_route_length_m=6.,
              drive=NS(field="current",_sweep_cache={"prior": .005}))
    def update(**kw):
        d = {**stopped_diag(),**kw}
        st = NS(name="r1_base",level=0,message="status",values=[NS(key=k,value=v) for k,v in d.items()])
        mn.MissionNode._on_diagnostics(node, NS(status=[st]))
    ops_startup.refresh_geometry(node)
    update()
    assert not node._latest_base_diag["restart"] and node._ops_boot==0
    if fault=="disconnect":
        update(serial_connected="False")
    else:
        update(lower_uptime_ms="2" if fault=="rollback" else "unknown")
    assert node._ops_boot==1 and "重启" in mn.MissionNode._drive_stop_reason(node)
    assert node.drive.field=="current" and not clears
    node.stage = "IDLE"
    ops_startup.refresh_geometry(node)
    ops_startup.refresh_geometry(node)
    assert clears==[1] and not node._ops_corrector.initialized and not node._ops_corrector.history
    assert node.drive.field is node._planned_path is node._last_absolute_ops is None
    assert not node._legs and not node.drive._sweep_cache
    save_ops_calibration(1.018, 2.46)
    ops_startup.refresh_geometry(node)
    assert clears==[1,1] and node.drive.ops_mount_yaw_deg==2.46
