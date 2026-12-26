"""Exercise the competition checkpoint dispatcher with real station motion and fake joints."""
from types import SimpleNamespace as NS
import math
import threading

import pytest

from r1_mission import mission_node, station_runtime
from r1_mission.drive_plan import distance
from r1_mission.station_ops import StationOpsRunner
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import StationAlignConfig
from test_station_closed_loop import Rig, _node
from test_station_plant import SampledRig

CODE = "156+123+516+231"


def workflow(r, n, *, fresh=True):
    r.pick_turntable_slot_to_tray = lambda slot, tray, **kw: operation("pick_raw", slot, tray)
    r.update_table_height_from_radius = lambda radius: None
    r.pick_ring_to_tray = lambda ring, tray: operation("pick_ring", ring, tray)
    r.place_tray_to_ring = lambda tray, ring, *, stacked: operation(
        "stack" if stacked else "place", ring, tray)

    def operation(action, at, tray):
        r.wait_arm()
        assert not any(r.vel_out)
        r.trace.append(dict(type=action, at=at, tray=tray))
        r.advance(.16)

    def pickup():
        return dict(ready=True, detected=True, calibrated=True, slot_colors=(1,5,6),
                    captured=r.time if fresh else 1., stamp_mono=r.time)

    def factory(stage):
        assert stage == r.stage
        return r.session

    n._parsed_task = parse_task_code(CODE)
    n._publish_station_twist = lambda *v: r.zero() if not any(v) else pytest.fail("legacy velocity")
    n.station_ops = StationOpsRunner(
        set_vision_mode=r.mode, publish_twist=n._publish_station_twist,
        read_turntable=None, read_pickup=pickup, read_rings=None, read_materials=lambda:[],
        arm_executor=r, report_progress=lambda *a:None, align_cfg=StationAlignConfig(),
        sleep_fn=r.advance, now_fn=lambda:r.time, pickup_timeout_s=.55,
        on_visual_aligned=lambda *args: pytest.fail("legacy callback"), session_factory=factory)
    n._run_station_checkpoint(r.stage)


@pytest.mark.parametrize("stage,layer,op,order", [
    ("RAW_PICK_1","turntable","pick_raw",["left","right","down"]),
    ("ROUGH_1","rings","place",[1,2,3]),
    ("STORAGE_1","rings","place",[1,2,3]),
    ("RAW_PICK_2","turntable","pick_raw",["right","left","down"]),
    ("ROUGH_2","rings","place",[2,3,1]),
    ("STORAGE_2","stacking","stack",[2,1,3]),
])
def test_checkpoint_chain(tmp_path, monkeypatch, stage, layer, op, order):
    raw = layer == "turntable"
    r = Rig(tmp_path, stage, random_mm=95. if raw else 0.,
            offset=(0.,0.,0.) if raw else (35.,-25.,3.5))
    n = _node(r, monkeypatch)
    workflow(r, n)
    kinds = [e["type"] for e in r.trace]
    arm = [e["layer"] for e in r.trace if e["type"]=="arm"]
    assert arm[0]==layer and arm[-1]=="travel"
    assert kinds.index("arm") < kinds.index("move") < kinds.index("aligned") < kinds.index(op)
    assert [e["at"] for e in r.trace if e["type"]==op] == order
    if raw:
        assert arm.count("turntable")==3
        assert r.trace[-1]["action"].startswith("离站")
        assert distance(r.true,r.nominal)<.008 and not r.corrector.history
    else:
        assert kinds.index("update") < kinds.index(op)
        assert kinds.count("update")==1
        assert kinds.count("pick_ring")==(3 if stage.startswith("ROUGH") else 0)


def test_old_pickup_cannot_trigger_grasp(tmp_path, monkeypatch):
    r = Rig(tmp_path, "RAW_PICK_1")
    with pytest.raises(RuntimeError, match="timed out waiting"):
        workflow(r, _node(r,monkeypatch), fresh=False)
    assert not any(e["type"]=="pick_raw" for e in r.trace)
    assert not any(r.vel_out)


@pytest.mark.parametrize("offset,phase", [(90.,.01), (90.,.48), (-95.,.22), (0.,.35)])
def test_scan_through_2hz_real_callback(tmp_path, monkeypatch, offset, phase):
    # The QR publisher reports counters at 2 Hz, independent of its detection rate.
    # Confirm only after three synthetic camera hits, latch until the next report.
    r = SampledRig(tmp_path, "QR_SCAN", random_mm=offset, phase=.015)
    n = _node(r,monkeypatch)
    n.enable_station_ops = True
    n._qr_last_scan, n._qr_hits, n._qr_scans, n._qr_stamp_ns = -math.inf, 0, 0, 0
    n._task_code_event = threading.Event()
    n._publish_status = lambda:None
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    n._qr_ready_at = None
    clock = NS(monotonic=lambda:r.time)
    monkeypatch.setattr(mission_node,"time",clock)
    monkeypatch.setattr(station_runtime,"time",clock)
    seq, hits, streak = 0, 0, 0
    last_hit = -math.inf
    report, frame = 1.+phase, 1.01
    confirmed = False
    def advance(dt):
        nonlocal seq,hits,streak,report,frame,last_hit,confirmed
        r.advance(dt)
        if r.time >= frame:
            seq+=1
            frame+=.05
            if abs(r.true.x-r.target.x) < .014:
                streak+=1
                hits+=1
                last_hit=r.time
                confirmed |= streak >= 3
            else:
                streak=0
        if r.time >= report:
            report+=.50
            sec=int(r.time)
            stamp=NS(sec=sec,nanosec=round((r.time-sec)*1e9))
            n._on_task_code(NS(header=NS(stamp=stamp),scans=seq,hits=hits,
                age_s=round(r.time-last_hit,1) if hits else -1.,confirmed=confirmed,
                latched=False,text=CODE if confirmed else ""))
    r.drive.sleep=advance
    assert r.session.scan(n._reset_qr_capture, n._read_confirmed_qr, 13.) == CODE
    assert not r.corrector.history and distance(r.true,r.nominal)<.008
    assert all(1.06 <= p.x <= 1.34 and abs(p.y-r.nominal.y)<.001 for p in r.trajectory)
    assert [e["layer"] for e in r.trace if e["type"]=="arm"] == ["qr","travel"]
    assert not any(r.vel_out) and not any(r.motor.sent)


@pytest.mark.parametrize("offset,hz", [(90.,25), (55.,25), (-86.,30), (0.,30), (100.,25), (-100.,25)])
def test_station_qr_live_camera_search_and_reset(tmp_path, monkeypatch, offset, hz):
    import cv2
    import numpy as np
    from r1_vision.station_qr import FrameVotes
    r = SampledRig(tmp_path, "QR_SCAN", random_mm=offset, phase=.015)
    n = _node(r, monkeypatch)
    n.enable_station_ops = True
    n._task_code_event = threading.Event()
    n._publish_status = lambda: None
    n.get_clock = lambda: NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    n._qr_ready_at = None
    clock = NS(monotonic=lambda: r.time)
    monkeypatch.setattr(mission_node, "time", clock)
    monkeypatch.setattr(station_runtime, "time", clock)
    # Model 25 / 30 Hz MJPEG and a narrow 16 mm reading zone. Real
    # symbols, backend and no-hit handling are tested in test_station_qr.
    data = cv2.imencode(".jpg", np.zeros((20, 20), np.uint8))[1].tobytes()
    reader = None
    frame = 0.
    def reset():
        nonlocal reader, frame
        assert r.frame_kind == "station_qr"
        n._reset_qr_capture()
        reader = FrameVotes(lambda:round(r.time*1e9), lambda grey:(r.code(), "synthetic"))
        frame = r.time+.012
    def advance(dt):
        nonlocal frame
        r.advance(dt)
        if reader and r.frame_kind == "station_qr" and r.time >= frame:
            sec, nsec = divmod(round(r.time*1e9), 10**9)
            img = NS(header=NS(stamp=NS(sec=sec,nanosec=nsec)), data=data)
            frame += 1./hz
            answer = reader.process(img, NS())
            if answer is not None:
                n._on_task_code(answer)
    r.drive.sleep = advance
    assert r.session.scan(reset, n._read_confirmed_qr, 13.) == CODE
    assert r.frame_kind == "idle" and reader.hits >= 3
    assert not r.corrector.history and distance(r.true,r.nominal) < .008
    assert not any(r.vel_out) and not any(r.motor.sent)


@pytest.mark.parametrize("zone", [1,2])
def test_whole_run_keeps_transform_across_both_batches(tmp_path, monkeypatch, zone):
    """Only the transitions between sites are virtual jumps in raw odometry.

    Carry forward the same corrector, including its nonidentity starting
    transform. Each station executes the real dispatcher and issues an upload
    with the transform actually sent after any successful visual correction.
    """
    from pathlib import Path
    from r1_mission.drive_plan import Pose
    from r1_mission.ops_calibration import OpsDriftCorrector
    from r1_mission.mission_definition import load_mission_definition
    from test_station_closed_loop import check_upload, anchor
    definition = load_mission_definition(Path(__file__).resolve().parents[1]/"config/mission.yaml")
    start = definition.start_zones[zone]
    corrector = OpsDriftCorrector()
    corrector.reset_to_start_zone(start, 90.)
    first = corrector.transform
    sequence = ("QR_SCAN","RAW_PICK_1","ROUGH_1","STORAGE_1","RAW_PICK_2",
                "ROUGH_2","STORAGE_2","RETURN_TO_START")
    random_shift = {"QR_SCAN":90., "RAW_PICK_1":95., "RAW_PICK_2":-95.}
    for i,(stage,next_stage) in enumerate(zip(sequence, sequence[1:])):
        fixed = stage not in random_shift
        before = corrector.transform
        nominal = anchor(stage)
        # New error in the incoming map frame. Derive raw coordinates
        # through the inverse of the previous map-from-odom transform.
        ex,ey,h = (8.,-6.,.55) if fixed else (3.,-2.,.30)
        x,y = (nominal.x+ex*.001-before.tx, nominal.y+ey*.001-before.ty)
        c,s = math.cos(before.dyaw),math.sin(before.dyaw)
        drift = (1000.*(c*x+s*y-nominal.x), 1000.*(-s*x+c*y-nominal.y),
                 h-math.degrees(before.dyaw))
        r = SampledRig(tmp_path/stage, stage, delay=.20, phase=.015, seed=i+3,
                       offset=(35.,-25.,3.5) if fixed else (0.,0.,0.),
                       gain=(.992,1.45,1.01), drift=drift, random_mm=random_shift.get(stage,0.))
        r.corrector = corrector
        n = _node(r,monkeypatch)
        def update(site,result):
            n._station_samples = r.readings[-16:]
            n._on_station_visual_aligned(site, result)
        r.session.update = update
        if stage == "QR_SCAN":
            assert r.session.scan(lambda:None, r.code,13.) == CODE
        else:
            workflow(r,n)
        assert not any(r.motor.sent) and not any(r.vel_out)
        published = [e["data"] for e in r.trace if e["type"]=="tf"]
        if fixed:
            assert len(published) == 1 and published[0] == corrector.transform != before
            assert distance(r.true, r.target) < .001
            assert corrector.history[-1].stage == stage and corrector.history[-1].accepted
        else:
            assert not published and before == corrector.transform
        goal = (Pose(start.x,start.y,math.radians(start.yaw_deg))
                if next_stage=="RETURN_TO_START" else None)
        assert check_upload(r,n,next_stage,goal=goal) == corrector.transform
    assert [e.stage for e in corrector.history] == ["ROUGH_1","STORAGE_1","ROUGH_2","STORAGE_2"]
    assert first != corrector.transform
