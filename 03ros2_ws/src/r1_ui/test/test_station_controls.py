"""Web reservation, stale-command rejection and preview checks without a ROS graph."""
import json
import threading
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission.drive_plan import Pose, distance
from r1_mission.mission_drive import Reading
from r1_mission.ops_calibration import OpsDriftCorrector
from r1_mission.station_bench import StationBench, anchor_transform
from r1_mission.station_nudge import MotionError
from r1_mission.station_runtime import frame_time
from r1_ui.station_controls import StationControls


def front(tmp_path):
    sent = []
    bridge = NS(
        group=None, _arm_track_io_lock=threading.Lock(), _mission_command_lock=threading.Lock(),
        ring_calib=NS(station_align_path=tmp_path/"station_align.json",
                      ring_station_path=tmp_path/"ring_station.json"),
        create_publisher=lambda *a:NS(publish=lambda x:sent.append(json.loads(x.data)),
                                     get_subscription_count=lambda:1),
        create_subscription=lambda *a, **kw:None,
        _pose_owner=None, _pose_start_blocker=lambda:False, _gate_feedback=lambda now:50,
        _rotate_gate=lambda:50, _mission_busy=lambda:False,
        _static_read_arm_state=lambda:{str(i):dict(homed=True, state_name="READY",
                            rx_mono=time.monotonic(), pos=0.) for i in range(3)})
    controls = StationControls(bridge, lambda:dict(turntable_view=dict(z=100.,x=0.,r=0.),
                                                 place_view=dict(z=135.,x=30.,r=0.,stack_z=170.)))
    return bridge, sent, controls


def msg(**fields):
    return NS(data=json.dumps(dict(sent_ns=time.monotonic_ns(), **fields)))


def test_reservations_and_controls(tmp_path):
    bridge, sent, jobs = front(tmp_path)
    body = dict(stage="ROUGH_1",action="reference",confirmed=True)
    with pytest.raises(ValueError):
        jobs.start(dict(body,confirmed=False))
    with pytest.raises(ValueError):
        jobs.start(dict(body,stage="QR_SCAN"))
    with pytest.raises(ValueError):
        jobs.start(dict(body,action="align"))
    bridge._pose_start_blocker=lambda:"急停"
    with pytest.raises(RuntimeError,match="急停"):
        jobs.start(body)
    assert not jobs.active and not sent
    bridge._pose_start_blocker=lambda:""
    key=jobs.start(body)["job"]
    assert sent[-1]["action"]=="reference" and jobs.active
    with pytest.raises(RuntimeError):
        jobs.start(body)
    jobs.receive(msg(job="x",kind="done",seq=400))
    assert jobs.active
    jobs.pulse("other")
    assert len(sent)==1
    jobs.pulse(key)
    assert sent[-1]["action"]=="pulse"
    jobs.receive(msg(job=key,kind="progress",seq=4,event={"type":"residual","ex":.42}))
    jobs.receive(msg(job=key,kind="done",seq=3))
    assert jobs.active and jobs.status()["events"][0]["ex"]==.42
    jobs.last_poll -= 1.5
    jobs.tick()
    assert sent[-1]["action"]=="cancel" and jobs.kind=="stopping"
    jobs.pulse(key)
    assert sent[-1]["action"]=="cancel"
    jobs.receive(msg(job=key,kind="error",seq=5,error="已停止"))
    assert not jobs.active and jobs.status()["error"]=="已停止"


def back():
    out=[]
    n=NS(create_publisher=lambda *a:NS(publish=lambda x:out.append(json.loads(x.data))),
         callback_group=None,create_subscription=lambda *a,**kw:None,
         _mission_lock=threading.Lock(),_mission_start_pending=False,_selection_busy=False,
         _bench_busy=False,state=0,_cancel_event=threading.Event(),_ops_lock=threading.Lock(),
         _station_faults=0,drive=NS(segment_client=NS(_token=0),
                                  _publish_stop=lambda:out.append("stop")),
         _ops_corrector=OpsDriftCorrector(),_execution_pose_blocker=lambda:"")
    return n,out,StationBench(n)


def test_request_blocked_and_old_lease():
    n,out,b=back()
    for i,key in enumerate(("_mission_start_pending","_selection_busy","_bench_busy","state")):
        setattr(n,key, 2 if key=="state" else True)
        b.receive(msg(job=f"{i:032x}",action="align",stage="ROUGH_1",confirmed=True))
        assert out[-1]["kind"]=="error"
        setattr(n,key,0)
    before=len(out)
    stale=msg(job="f"*32,action="align",stage="ROUGH_2",confirmed=True)
    d=json.loads(stale.data)
    d["sent_ns"]-=900_000_000
    b.receive(NS(data=json.dumps(d)))
    assert not n._bench_busy and len(out)==before
    b.current="5"*32
    b.last_pulse=time.monotonic()-1.3
    assert b.stop_reason()
    b.receive(msg(job=b.current,action="pulse"))
    assert not b.pulse.is_set()
    b.receive(msg(job=b.current,action="cancel"))
    assert out[-1]=="stop"


def test_preview_no_global_ops_and_manual_anchor():
    n,out,b=back()
    start=Pose(.35,1.20,-1.57079632679)
    pos=Pose(.426,.127,.033)
    b.tf=anchor_transform(pos,start)
    b.nominal=start
    n._odometry=Reading(pos,(0.,0.,0.),time.monotonic())
    assert distance(b.read().pose,start)<1e-7
    assert not n._ops_corrector.initialized
    now=time.monotonic()
    n._station_samples=[Reading(Pose(pos.x+.011,pos.y+.006,pos.yaw+.009),
                                (0.,0.,0.),now+t*.020) for t in range(-6,1)]
    b.preview("ROUGH_1",NS(aligned=True))
    assert out[-1]["event"]["simulated"] and out[-1]["event"]["accepted"]
    assert out[-1]["event"]["dist_mm"] > 10.
    assert not n._ops_corrector.history and not n._ops_corrector.initialized
    with pytest.raises(MotionError):
        b.preview("RAW_PICK_2",NS(aligned=True))
    b.anchor=(start,b.tf,100.,0)
    n._latest_base_diag=dict(lower_uptime_ms=50)
    b.wait_arm=lambda:None
    with pytest.raises(MotionError):
        b._position("align")


def test_camera_time_uses_capture_epoch():
    stamp=NS(sec=33,nanosec=1000)
    message=NS(header=NS(stamp=stamp))
    n=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=33_860_000_000)))
    assert frame_time(n,message)["captured"]==float("-inf")
    stamp.nanosec=800_000_000
    fresh=frame_time(n,message)
    assert fresh["stamp_ns"]==33_800_000_000
    assert .059 <= time.monotonic()-fresh["captured"] < .090


def test_handler_motion_exclusion_and_independent_stop(tmp_path):
    from r1_ui.bridge_node import Handler
    n, sent, ctl = front(tmp_path)
    n.station_controls = ctl
    seen = []
    n.stop = lambda hard: seen.append(("stop",hard))
    n.arm_command = lambda args: seen.append(("arm",args["op"]))
    h = object.__new__(Handler)
    h.bridge = n
    replies = []
    h._send_json = lambda body, status=200: replies.append((status, body))
    def submit():
        h.do_POST()
        return replies.pop()
    def request(path, **body):
        h.path = "/api/"+path
        h._body_json = lambda: body
        return submit()
    code, response = request("stations/run", action="reference", stage="STORAGE_2", confirmed=True)
    assert code == 200 and ctl.active
    assert request("control/arm", op=2)[0] == 409
    assert request("screen/start")[0] == 409
    assert request("control/workcell_pose", action="go")[0] == 409
    with ctl.http:
        assert request("stations/pulse",job=response["job"])[0] == 200
        assert sent[-1]["action"] == "pulse"
        assert request("stations/cancel",job="older-request")[0] == 200
        assert sent[-1]["action"] == "pulse"
        assert request("stations/cancel")[0] == 200
        assert sent[-1]["action"] == "cancel"
        assert request("control/arm", op=3)[0] == 200
        h._body_json = lambda: pytest.fail("stop must not wait on body")
        for path in ("estop", "stop", "disconnect"):
            h.path = "/api/control/"+path
            assert submit()[0] == 200 and h.close_connection
    assert seen == [("arm",3),("stop",True),("stop",False),("stop",False)]
    ctl.receive(msg(job=response["job"],kind="error",seq=1,error="stopped"))
    assert not ctl.active
    n._mission_busy = lambda: True
    assert request("control/workcell_pose", action="go")[0] == 409
    assert request("ring_calib/capture")[0] == 409


@pytest.mark.parametrize("age,gap,cancel", [(96., .1, False), (119.9, .9, False),
                                           (120.01, .1, True), (1., .96, True)])
def test_arm_recoil_lease_and_browser_watchdog(tmp_path, age, gap, cancel):
    _, sent, jobs = front(tmp_path)
    jobs.job, jobs.stage, jobs.kind = "online", "ROUGH_1", "micro"
    now = time.monotonic()
    jobs.started, jobs.last_poll, jobs.last_response = now-age, now-gap, now
    jobs.tick()
    assert bool(sent) == cancel
    if cancel:
        assert sent[-1]["action"] == "cancel"
