"""ROS adapters, static frames, service guards, and all-station telemetry."""
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import pytest

from r1_mission import mission_node, station_runtime
from r1_mission.mission_drive import DriveError, MissionDrive
from r1_mission.run_recorder import RunRecorder
from r1_mission.station_calibration import CalibrationError
from r1_mission.station_nudge import MotionError
from test_station_closed_loop import Rig, _node, check_upload


def test_qr_requires_recent_real_scans_and_new_hits(monkeypatch):
    n = object.__new__(mission_node.MissionNode)
    n.enable_station_ops = True
    n._qr_last_scan, n._qr_hits, n._qr_scans, n._qr_stamp_ns = -math.inf, 0, 0, 0
    now = [12.]
    clock = NS(monotonic=lambda:now[0])
    monkeypatch.setattr(mission_node, "time", clock)
    monkeypatch.setattr(station_runtime, "time", clock)
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=int(now[0]*1e9)))
    n._task_code_event = threading.Event()
    n._publish_status = lambda:None
    code = "156+123+516+231"
    n._reset_qr_capture()

    def send(t, seq, hits, *, age=0., latched=False, confirmed=True, text=code):
        sec = int(t)
        n._on_task_code(NS(header=NS(stamp=NS(sec=sec,nanosec=round((t-sec)*1e9))),
            hits=hits, scans=seq, age_s=age, text=text, latched=latched, confirmed=confirmed))

    now[0] = 12.25
    send(11.90, 10, 1)
    send(12.04, 11, 2, age=.1)
    send(12.06, 12, 3, latched=True)
    send(12.10, 13, 4, confirmed=False)
    send(12.12, 14, 5, text="123+456")
    send(12.01, 19, 7)
    assert not n._read_confirmed_qr()
    now[0] = 12.75
    send(12.74, 14, 5)  # publisher timer, no new frames
    with pytest.raises(DriveError, match="0.6"):
        n._read_confirmed_qr()
    n._reset_qr_capture()
    now[0] = 13.
    send(12.92, 18, 8, age=.05)
    assert n._read_confirmed_qr() == code


def test_only_clean_rough2_allows_explicit_fallback():
    import time
    latest = NS(accepted=True, stage="ROUGH_2")
    ok = NS(stacking_fallback_to_ops=False, _rough2_health=27, _station_faults=27,
            _ops_lock=threading.Lock(), _ops_corrector=NS(history=[latest]),
            _arm_stop_reason=lambda:"", _dock_diag_at=time.monotonic(),
            _latest_base_diag=dict(emergency_stop="False", link_alive="True",
                                   serial_connected="True", pose_valid="True", motion_ready="True",
                                   message="ready", safety_flags="0x0a",
                                   status_age_s="0.021",motor_ready="True"))
    allow = station_runtime.stacking_allowed
    assert not allow(ok, "STORAGE_2")
    ok.stacking_fallback_to_ops = True
    assert allow(ok, "STORAGE_2")
    assert not any(allow(ok, name) for name in ("STORAGE_1", "ROUGH_2", "RAW_PICK_2"))
    latest.stage = "ROUGH_1"
    assert not allow(ok, "STORAGE_2")
    latest.stage, latest.accepted = "ROUGH_2", False
    assert not allow(ok,"STORAGE_2")
    latest.accepted = True
    ok._station_faults += 1
    assert not allow(ok,"STORAGE_2")
    ok._station_faults -= 1
    ok._latest_base_diag["link_alive"] = "False"
    assert allow(ok, "STORAGE_2")
    ok._latest_base_diag["serial_connected"] = "False"
    assert not allow(ok,"STORAGE_2")


def test_run_report_keeps_last_station_when_diagnostics_full(tmp_path):
    rec = RunRecorder(log_dir=str(tmp_path))
    rec.start_run(start_zone=1, controller_mode="ops", total_checkpoints=8)
    for n in range(81):
        rec.record_diag_event({"fault": n})
        rec.record_station_event({"type":"residual", "step":n, "ex": .01*n})
    rec.record_station_event(dict(stage="STORAGE_2", type="ops_update", dx_mm=1.12,
                                  dy_mm=-4.20, dyaw_deg=.3, steps=1))
    artifact = rec.finish_run(status="error")
    doc = json.loads(Path(artifact["report_path"]).read_text(encoding="utf8"))
    assert len(doc["diagnostics"]["events"]) == 50
    assert len(doc["station_events"]) == 82
    assert doc["station_events"][-1]["dy_mm"] == -4.20
    rec.start_run(start_zone=2, controller_mode="ops", total_checkpoints=8)
    assert not rec._station_events


def test_production_observation_adapter_and_transform(tmp_path, monkeypatch):
    """Command goes through MissionDrive and ROS callbacks, including camera time."""
    r = Rig(tmp_path, offset=(35.,-25.,3.5), drift=(8.,-6.,.55))
    n = _node(r, monkeypatch)
    clock = NS(monotonic=lambda:r.time, sleep=r.advance)
    monkeypatch.setattr(mission_node,"time",clock)
    monkeypatch.setattr(station_runtime,"time",clock)
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1.e9)))
    n._station_lock = threading.Lock()
    n._poses_path = tmp_path/"workcell_poses.json"
    n._poses_path.write_text(json.dumps(r.poses),encoding="utf8")
    n.arm_executor = r
    n._station_store = r.store
    n._set_vision_mode = r.mode
    n._arm_stop_reason = lambda:""
    n._drive_reading = lambda *, station=False: r.read()
    n._vision_rings = None
    n._read_arm_state = r.axis_feedback
    n.recorder.record_station_event = r.trace.append
    n.drive = object.__new__(MissionDrive)
    n.drive.field = r.field
    n.drive.segment_client = NS(_token=0)
    n.drive._smoothed_history = ()
    n.drive.checkpoint_reached = lambda:None
    n.drive.output = NS(publish=lambda msg:r.command(None, (msg.linear.x, msg.linear.y, msg.angular.z)))
    n._latest_base_diag = dict(emergency_stop="False",link_alive="False",motor_ready="True",
         serial_connected="True", pose_valid="True", motion_ready="True", message="ready", safety_flags="0x0a",
         status_age_s=".02",actual_valid_mask="15",wheel_rpm="0,0,0,0",actual_rpm_x10="0,0,0,0")
    n._dock_diag_at = r.time
    session = n._make_station_session("ROUGH_1")
    session.motion.now = clock.monotonic

    def advance(dt):
        r.advance(dt)
        n._station_samples = r.readings[-16:]
        n._dock_diag_at = r.time
        n._latest_base_diag["wheel_rpm"] = "0,0,0,0" if not any(r.vel_out) else "1,1,1,1"
        if r.captured:
            sec, ns = divmod(r.captured["stamp_ns"],10**9)
            n._on_vision_rings(NS(header=NS(stamp=NS(sec=sec,nanosec=ns)),scope="full",
                rings=[NS(center_x=x,center_y=y) for x,y in r.captured["centres"]], detected=True,
                stable=True, calibrated=True, error_x_mm=0., error_y_mm=0.,
                angle_error_deg=0., position_error_mm=0.))

    session.motion.sleep = advance
    answer = session.align_station()
    assert answer.steps == 2 and answer.xy_mm < 1.
    assert r.arm_pose["z"] == r.poses["place_view"]["z"]
    assert check_upload(r,n,"STORAGE_1") == r.corrector.transform
    assert [e["type"] for e in r.trace].count("ops_update") == 1
    assert not any(r.vel_out)
    n.drive.segment_client._token = 42
    with pytest.raises(DriveError, match="F429"):
        n._make_station_session("ROUGH_1")


def test_changed_pose_rejected_before_motion(tmp_path):
    rig = Rig(tmp_path, "STORAGE_2", offset=(22.,0.,-2.))
    rig.poses["place_view"]["stack_z"] += 3.1
    with pytest.raises(CalibrationError,match="变更|修改"):
        rig.session.align_station()
    assert not rig.corrector.history and not any(e["type"]=="arm" for e in rig.trace)


def test_unplug_after_start_of_search_stops(tmp_path):
    r = Rig(tmp_path,"RAW_PICK_1",random_mm=95.)
    r.session.align._frame = lambda layer: r.captured if r.time < 1.5 else None
    with pytest.raises(MotionError,match="0.6"):
        r.session.align_station()
    assert not r.corrector.history and not any(r.vel_out)
    assert all(abs(p.x-2.05)<1e-6 for p in r.trajectory)
