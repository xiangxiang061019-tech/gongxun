"""StationBench + production diagnostics, with simulated OPS, camera and motor I/O."""
import json
from contextlib import nullcontext
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission import mission_node, station_bench, station_runtime
from r1_mission.drive_plan import distance
from r1_mission.mission_drive import MissionDrive, Reading
from r1_mission.station_nudge import MotionError, body_target
from test_station_closed_loop import Rig, _node


def diagnostic(n, **changes):
    values = dict(link_alive="False", serial_connected="True", motion_ready="True",
                  motion_blocker="", emergency_stop="False", status_age_s="0.060",
                  motor_ready="True", safety_flags="0x0a", actual_valid_mask="15",
                  wheel_rpm="0,0,0,0", actual_rpm_x10="0,0,0,0", pose_valid="True",
                  lower_uptime_ms="41000")
    message = changes.pop("message", "ready")
    if changes.pop("no_status", False):
        values = dict(serial_connected="False", motion_ready="False", status_age_s="never")
    values.update(changes)
    items = [NS(key=k, value=v) for k, v in values.items() if v is not None]
    n._on_diagnostics(NS(status=[NS(name="r1_base", values=items, message=message, level=0)]))


@pytest.fixture
def setup_station(tmp_path, monkeypatch):
    rig = Rig(tmp_path)
    n = _node(rig, monkeypatch)
    clock = NS(monotonic=lambda: rig.time)
    for mod in (mission_node, station_runtime, station_bench):
        monkeypatch.setattr(mod, "time", clock)
    n._cancel_event = threading.Event()
    n._bench_busy = True
    n._last_diag_anomaly_key = None
    n.mission = NS(checkpoints=[n.target])
    n.create_publisher = n.create_subscription = lambda *a, **kw: None
    n.callback_group = None
    n._bench = b = station_bench.StationBench(n)
    b.pulse.set()
    b.event = rig.trace.append
    n._station_lock = threading.Lock()
    n._poses_path = tmp_path/"workcell_poses.json"
    n._poses_path.write_text(json.dumps(rig.poses), encoding="utf8")
    monkeypatch.setattr(station_bench, "load_workcell_poses", lambda *a, **kw: rig.poses)
    n._station_store, n.arm_executor = rig.store, rig
    n._set_vision_mode = rig.mode
    n._read_obs = lambda name: rig.captured
    n._read_arm_state = rig.axis_feedback
    n.enabled = []
    n._set_base_motion = lambda enabled: (n.enabled.append(enabled) is None, "")
    n.drive = object.__new__(MissionDrive)
    n.drive.prepare = n.drive.snapshot = n.drive.checkpoint_reached = lambda: None
    n.drive.field = rig.field
    n.drive.segment_client = NS(_token=0)
    n.drive._smoothed_history = ()
    n.drive.output = NS(publish=lambda msg: rig.command(None, (
        msg.linear.x, msg.linear.y, msg.angular.z)))

    def advance(dt):
        rig.advance(dt)
        b.last_pulse = rig.time
        sample = rig.readings[-1]
        n._odometry = Reading(sample.pose, sample.velocity, sample.stamp)
        n._station_samples = rig.readings[-16:]
        active = any(rig.vel_out)
        diagnostic(n, lower_uptime_ms=str(40000+round(rig.time*1000)),
                   link_alive=str(active), wheel_rpm="1,1,1,1" if active else "0,0,0,0")

    clock.sleep = advance
    advance(0)
    motion = n.drive.station_motion

    def simulated(*args):
        result = motion(*args)
        result.now, result.sleep = clock.monotonic, advance
        return result

    n.drive.station_motion = simulated
    return n, rig, advance


def run(n, action):
    b = n._bench
    b._job_faults = n._station_faults  # receive() would set this before the worker
    b._run(n.target.stage, action)
    b._job_faults = None


def test_idle_bench_chain(setup_station, monkeypatch):
    n, rig, advance = setup_station
    n._mission_lock = threading.Lock()
    n._selection_busy = n._bench_busy = n._mission_start_pending = False
    n.state = 0
    n.get_logger = lambda: NS(info=lambda _: None, error=lambda _: None)
    b = n._bench
    rig._sent = False
    b._publish = lambda key, kind, **kw: records.append((kind, kw))
    station_bench.time.monotonic_ns = lambda: int(rig.time*1e9)
    monkeypatch.setattr(station_bench, "try_bus", nullcontext)

    # Run the actual receiver, worker and finally cleanup synchronously.
    def thread(target, args, name, daemon):
        def start():
            b.receive(NS(data=json.dumps(dict(job=b.current, action="pulse",
                                              sent_ns=int(rig.time*1e9)))))
            target(*args)
        return NS(start=start)

    monkeypatch.setattr(station_bench, "threading", NS(Thread=thread))
    for index, action in enumerate(("anchor", "reference", "micro", "align")):
        for _ in range(10):
            advance(.15)
            assert n._latest_base_diag["link_alive"] == "False"
            assert n._latest_base_diag["serial_connected"] == "True"
            assert n._latest_base_diag["motion_ready"] == "True"
            assert station_runtime.diag_reason(n) == ""
        if action == "align":
            rig.true = body_target(rig.nominal, 35., -25., 3.5)
            advance(.3)
        records = []
        n.enabled.clear()
        b.receive(NS(data=json.dumps(dict(job=f"{index:032x}", stage=n.target.stage,
                                         action=action, sent_ns=int(rig.time*1e9), confirmed=True))))
        assert records[0][0] == "accepted" and records[-1][0] == "done", records
        assert not n._bench_busy
        assert n.enabled == ([True, False] if action in ("micro", "align") else [])
        assert n._station_faults == 0 and n._bench.anchor
        assert not any(rig.vel_out)
    assert rig.store.read("rings")["micro_calibration"]["complete"]
    assert distance(rig.true, rig.nominal) < .0012
    assert any(e["type"] == "ops_preview" for e in rig.trace)
    assert not rig.corrector.history  # single station never changes the race TF


@pytest.mark.parametrize("fault", [
    dict(serial_connected="False"), dict(serial_connected=None), dict(no_status=True),
    dict(status_age_s="0.30"), dict(status_age_s="0.25"), dict(status_age_s="-0.01"),
    dict(status_age_s="NaN"), dict(status_age_s="never"), dict(status_age_s=None),
    dict(emergency_stop="True"), dict(motor_ready="False"), dict(pose_valid="False"),
    dict(safety_flags="0x01"), dict(safety_flags="0x04"), dict(safety_flags="0x10"),
    dict(safety_flags="??"), dict(safety_flags=None), dict(lower_uptime_ms="10"),
    dict(motion_blocker="OPS blocked"), dict(motion_ready="False"), dict(message="error")
], ids=lambda d: str(d))
def test_real_fault_invalidates_anchor_even_after_recovery(setup_station, fault):
    n, rig, advance = setup_station
    run(n, "anchor")
    epoch = str(40000+round(rig.time*1000))
    diagnostic(n, **({"lower_uptime_ms": epoch} | fault))
    assert station_runtime.diag_reason(n) and n._station_faults == 1
    with pytest.raises(MotionError):
        n._bench.enable()
    advance(.2)
    assert not station_runtime.diag_reason(n)
    with pytest.raises(MotionError, match="登记车位"):
        run(n, "micro")
    assert not n.enabled


def test_freshness_gap_and_interlocks(setup_station):
    n, rig, advance = setup_station
    run(n, "anchor")
    n._dock_diag_at = rig.time-.61
    assert station_runtime.diag_reason(n)
    advance(.01)
    assert station_runtime.diag_reason(n) and n._station_faults == 1
    advance(.01)
    with pytest.raises(MotionError, match="登记车位"):
        run(n, "align")
    n.drive.segment_client._token = 42
    assert "F429" in station_runtime.diag_reason(n)
    n.drive.segment_client._token = 0
    n._cancel_event.set()
    assert station_runtime.diag_reason(n)


def test_recovered_glitch_aborts_current_job(setup_station):
    n, _, advance = setup_station
    n._bench._job_faults = n._station_faults
    diagnostic(n, motor_ready="False")
    advance(.2)
    assert n._latest_base_diag["motor_ready"] == "True"
    assert station_runtime.diag_reason(n)
    with pytest.raises(MotionError):
        n._bench.enable()
    assert not n.enabled


@pytest.mark.parametrize("field, value", [("wheel_rpm", "0,0,1,0"), ("wheel_rpm", "bad"),
                                         ("actual_valid_mask", "7")])
def test_arm_recoil_static_guard_uses_real_diagnostics(setup_station, field, value):
    n, rig, advance = setup_station
    run(n, "anchor")
    s = station_runtime.make_session(n, n.target, bench=n._bench)
    assert not s.motion.static_guard()
    n._latest_base_diag[field] = value
    assert s.motion.static_guard()
