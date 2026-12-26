"""Eight-route mission, measured station loops, real OPS windows and on-disk telemetry."""
from contextlib import nullcontext
from functools import partial
from itertools import groupby
import json
import math
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission import mission_node as mn, workcell_config as wc
from r1_mission.arm_executor import ArmWorkcellExecutor, WorkcellPoses
from r1_mission.run_recorder import RunRecorder
from r1_mission.station_calibration import FIXED, RAW, view_pose
from r1_mission.station_nudge import StationMotion, body_target
from r1_mission.station_ops import StationOpsRunner
from r1_mission.visual_align import StationAlignConfig
from test_station_closed_loop import Rig, VIEWS, _node, anchor, seed_config


STAGES = ("QR_SCAN", "RAW_PICK_1", "ROUGH_1", "STORAGE_1",
          "RAW_PICK_2", "ROUGH_2", "STORAGE_2", "RETURN_TO_START")


def checkpoint(stage):
    p = anchor(stage if stage != "RETURN_TO_START" else "QR_SCAN")
    return NS(stage=stage, name=stage, x=p.x, y=p.y, yaw_deg=math.degrees(p.yaw),
              wait_for_task_code=stage == "QR_SCAN", timeout_s=15., dwell_s=0.)


@pytest.fixture
def tour(tmp_path, monkeypatch):
    monkeypatch.setitem(VIEWS["travel"], "z", 130.)
    r = Rig(tmp_path, "ROUGH_1", drift=(2., -1., .05))
    seed_config(r.store, "turntable")
    n = _node(r, monkeypatch)
    clock = NS(monotonic=lambda: r.time)
    monkeypatch.setattr(mn, "time", clock)
    monkeypatch.setattr(mn, "RunMission", NS(Result=lambda: NS(success=False, message="")))
    n._mission_lock = threading.Lock()
    n._task_code_event, n._cancel_event = threading.Event(), threading.Event()
    n._planned_zone = None
    n._bench = NS(invalidate=lambda: None)
    n._station_store = r.store
    n._station_samples = r.readings
    n._latest_base_diag = dict(actual_valid_mask=15, wheel_rpm="0,0,0,0")
    n.ops_local_origin = n.enable_station_ops = False
    n.publish_map_to_odom = n.enable_visual_align = True
    n._poses_path = tmp_path/"workcell_poses.json"
    doc = {k: view_pose(VIEWS, layer) for k, layer in
           (("travel", "travel"), ("turntable_view", "turntable"), ("place_view", "rings"))}
    n._poses_path.write_text(json.dumps(doc))
    params = {"station_align_only": True}
    reads, messages, legs, wire, waits = [], [], [], [], []
    n.get_parameter = lambda name: reads.append(name) or NS(value=params.get(name, False))
    n.get_logger = lambda: NS(info=lambda s: None, error=messages.append, warn=messages.append)
    n._navigation_setup_timer = nullcontext
    n._build_config_snapshot = lambda: {}
    n._publish_status = n._clear_costmaps = lambda: None
    n._drive_stop_reason = lambda: ""
    n._wait_cancelable = lambda dt: True
    n._wait_task_code = lambda dt: waits.append(dt) or True
    n._drive_reading = lambda **kw: r.read()
    n._read_arm_state = r.axis_feedback
    n._read_obs = lambda key: r.captured
    n._set_vision_mode = r.mode
    n._plan_route = lambda *a, **kw: list(range(8))
    n._store_route = lambda route: setattr(n, "_legs", route)
    seq = list(map(checkpoint, STAGES))
    n.mission = NS(start_zones={1: seq[-1]}, checkpoint_sequence=lambda zone: seq, checkpoints=seq)
    report = tmp_path/"tour.json"
    n.recorder = RunRecorder(log_file=str(report), sample_interval_s=0.)

    def run(i, timeout, update, **kw):
        stage = STAGES[i]
        assert kw["stage"] == stage
        legs.append(kw)
        # Change the configured value after departure. Only the next run may use it.
        params["station_align_only"] = False
        if stage in RAW + FIXED:
            r.stage = stage
            r.layer = "turntable" if stage in RAW else "rings"
            r.nominal = r.target = anchor(stage)
            r.true = body_target(r.nominal, 8., -4., .2)
            r.advance(.25)
        n.recorder.record_sample(stage=stage, phase="dock", pose=r.read().pose, velocity=r.vel,
                                 command=r.vel_out, clearance_m=.10)
        return True, ""

    def station_motion(read, quiet, guard):
        return StationMotion(r.field, read, r.command, r.zero, lambda item: not any(r.vel_out),
                             lambda: r.block, now=lambda: r.time, sleep=r.advance)

    n.drive = NS(controller_mode="ops", set_sample_callback=lambda f: None, prepare=lambda: None,
                 snapshot=lambda: r.field, stop=r.zero, ops_fast_route=False, last_leg_metrics={},
                 checkpoint_reached=lambda: None, lateral=NS(longest=0.), replans=0, run=run,
                 station_motion=station_motion)
    # Stub the ROS transport so the full tour passes through MissionNode's
    # actual command guard, including the stop path.
    r.gripper_pos = 1051
    def read_gripper():
        return ({"pos": r.gripper_pos, "moving": False, "online": True, "rx_mono": r.time},
                {"captured_mask": 7, "open_raw": 2401})
    def send(req):
        op, axis, target = req.op, req.axis, req.target_cmm
        wire.append((op, axis, target))
        assert (op in (2, 3) and axis in (0, 1, 2)) or (op == 20 and axis == 2) or (op == 9 and axis == 0 and target == int(n._workcell_poses.fallback_open_pos))
        if op == 2:
            r.arm_pose["zxr"[axis]] = target/100.
        elif op == 20 and axis == 2:
            r.gripper_pos = 2401
        elif op == 9 and axis == 0:
            r.gripper_pos = target
        r.advance(.005)
        return NS(result=lambda: NS(success=True, message=""))

    monkeypatch.setattr(mn, "ArmCommand", NS(Request=NS))
    n.arm_command_client = NS(wait_for_service=lambda **kw: True, call_async=send)
    n._wait_future = lambda *args, **kw: True
    n.arm_executor = ArmWorkcellExecutor(WorkcellPoses(), n._send_arm_cmd, r.axis_feedback,
        read_gripper, sleep_fn=r.advance, now_fn=lambda: r.time)
    n.station_ops = StationOpsRunner(set_vision_mode=r.mode, publish_twist=None, read_turntable=None,
        read_pickup=None, read_rings=None, arm_executor=n.arm_executor, report_progress=None,
        align_cfg=StationAlignConfig(), session_factory=n._make_station_session)
    goal = NS(request=NS(start_zone=1, wait_for_task_code=False, perform_startup_scan=False),
              is_cancel_requested=False, succeed=lambda: None, abort=lambda: None, canceled=lambda: None)
    return NS(**locals())


@pytest.mark.parametrize("wait", [False, True])
def test_eight_stops_four_real_updates_no_grasp(tour, wait):
    t = tour
    t.goal.request.wait_for_task_code = wait
    if wait:
        # Normal R3 loader, including a taught QR view, still never needs a task code for grasp.
        t.doc["qr_view"] = VIEWS["qr_view"]
        t.n._poses_path.write_text(json.dumps(t.doc))
    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert t.reads.count("station_align_only") == 1 and not t.n._active_align_only
    assert len(t.waits) == int(wait) and t.n._parsed_task is None
    assert [k["stage"] for k in t.legs] == list(STAGES)
    assert all(k["xy_tol"] == .015 and k["yaw_tol"] == math.radians(2.) for k in t.legs[1:7])
    assert t.wire and all((op == 2 and axis in (1, 2)) or (op == 20 and axis == 2) for op, axis, _ in t.wire)
    assert (20, 2, 0) in t.wire and t.r.gripper_pos == 2401
    assert t.r.arm_pose == view_pose(VIEWS, "travel")
    # Corrections re-arm the same detector after a move to discard old frames.
    modes = [e["mode"] for e in t.r.trace if e["type"] == "vision"]
    assert modes.count("idle") == 6
    assert [mode for mode, _ in groupby(modes)] == [
        "turntable", "idle", "ring_station", "idle", "ring_station", "idle"]*2
    assert len([e for e in t.r.trace if e["type"] == "tf"]) == 5  # initial transform + four resets
    telem = json.loads(t.report.read_text(encoding="utf8"))
    assert len(telem["legs"]) == len(telem["trajectory"]) == 8
    events = telem["station_events"]
    assert [e["layer"] for e in events if e["type"] == "view"] == ["turntable", "rings", "rings"]*2
    updates = [e for e in events if e["type"] == "ops_update"]
    assert [e["stage"] for e in updates] == list(FIXED)
    assert all(e["accepted"] and {"dx_mm","dy_mm","dyaw_deg"} <= e.keys() for e in updates)
    assert {e["stage"] for e in events if e["type"] == "residual"} == set(RAW+FIXED)
    assert not any(e["type"] == "ops_fallback" for e in events)
    assert json.loads(t.n._poses_path.read_text()) == t.doc


def test_saved_travel_restored_and_unrelated_settings_ignored(tour, monkeypatch):
    t = tour
    monkeypatch.setitem(VIEWS["travel"], "z", 90.)
    t.r.arm_pose["z"] = 85.
    t.doc["travel"]["z"] = 90.
    t.doc["qr_view"] = VIEWS["qr_view"]
    t.doc["place_view"]["stack_z"] = 200.
    t.doc.update(tray_turntable={"captured_mask": 0}, below_grab={"grab_z_mm": "unset"},
                 ring_slots={"1": {"work_z": "unset"}})
    t.n._poses_path.write_text(json.dumps(t.doc))
    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert [z for op, axis, z in t.wire if op == 2 and axis == 0] == [9000] + [13000, 9000] * 6
    assert t.r.arm_pose == t.doc["travel"]
    assert json.loads(t.n._poses_path.read_text()) == t.doc


@pytest.fixture
def r1_tour(tour, tmp_path, monkeypatch):
    t = tour
    cal = tmp_path / "arm_calibration.json"
    cal.write_text(json.dumps({"arm_limits": {"0": {"max_limit": 100.},
                                               "2": {"rotate_min_z_mm": 70.}}}))
    # Both the full loader and the alignment-only fallback read the same limits.
    monkeypatch.setattr(mn, "load_workcell_poses", partial(mn.load_workcell_poses, calibration_path=cal))
    monkeypatch.setattr(wc, "calibration", partial(wc.calibration, path=cal))
    for name, z in (("travel", 70.), ("turntable_view", 100.), ("place_view", 99.99)):
        monkeypatch.setitem(VIEWS[name], "z", z)
        t.doc[name]["z"] = z
    t.doc["qr_view"] = dict(VIEWS["qr_view"], z=100.)
    t.n._poses_path.write_text(json.dumps(t.doc))
    for layer in ("turntable", "rings"):
        seed_config(t.r.store, layer)
    t.r.arm_pose["z"] = 100.02
    return t


def test_r1_safe_heights_eight_stops(r1_tour):
    t = r1_tour
    before = t.n._poses_path.read_bytes()
    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert t.n._workcell_poses.limits["z"]["safe"] == 70.
    assert [leg["stage"] for leg in t.legs] == list(STAGES)
    assert not t.waits and t.n._parsed_task is None
    assert all((op == 2 and axis in (0, 1, 2)) or (op == 20 and axis == 2) for op, axis, _ in t.wire)
    assert (20, 2, 0) in t.wire and t.r.gripper_pos == 2401
    z_targets = [z for op, axis, z in t.wire if op == 2 and axis == 0]
    assert z_targets == [7000] + [10000, 7000, 9999, 7000, 9999, 7000] * 2
    assert t.r.arm_pose == t.doc["travel"] and t.n._workcell_poses.travel.z == 70.
    assert t.n._poses_path.read_bytes() == before
    events = json.loads(t.report.read_text(encoding="utf8"))["station_events"]
    assert [e["pose"]["z"] for e in events if e["type"] == "view"] == [100., 99.99, 99.99] * 2
    updates = [e for e in events if e["type"] == "ops_update"]
    assert [e["stage"] for e in updates] == list(FIXED) and all(e["accepted"] for e in updates)
    assert sum(e["type"] == "tf" for e in t.r.trace) == 5


def test_r1_travel_can_be_above_one_view_and_below_the_other(r1_tour, monkeypatch):
    t = r1_tour
    for name, z in (("travel", 95.), ("turntable_view", 82.5)):
        monkeypatch.setitem(VIEWS[name], "z", z)
        t.doc[name]["z"] = z
    seed_config(t.r.store, "turntable")
    t.n._poses_path.write_text(json.dumps(t.doc))
    result = t.n._execute_mission(t.goal)
    assert result.success, result.message
    assert [z for op, axis, z in t.wire if op == 2 and axis == 0] == [9500] + [8250, 9500, 9999, 9500, 9999, 9500] * 2
    assert t.r.arm_pose == t.doc["travel"]


@pytest.mark.parametrize("name", ["travel", "turntable_view", "place_view"])
def test_r1_below_safe_refused_before_departure(r1_tour, name, monkeypatch):
    t = r1_tour
    t.doc[name]["z"] = 69.99
    t.n._poses_path.write_text(json.dumps(t.doc))
    # Bind the detector to the low view so a stale calibration cannot mask a bad Z gate.
    if name != "travel":
        monkeypatch.setitem(VIEWS[name], "z", 69.99)
        seed_config(t.r.store, "turntable" if name == "turntable_view" else "rings")
    result = t.n._execute_mission(t.goal)
    assert not result.success and "安全" in result.message
    assert not t.legs and not t.wire


def test_plain_map_needs_neither_arm_nor_station_files(tour):
    t = tour
    t.params["station_align_only"] = False
    t.n.enable_visual_align = False
    t.n._poses_path.write_text("{}")
    t.n._read_arm_state = lambda: pytest.fail("plain map attempted to use arm")
    result = t.n._execute_mission(t.goal)
    assert result.success, result.message
    assert len(t.legs) == 8 and not t.wire and not t.waits
    assert not any("xy_tol" in k for k in t.legs[1:7])
    assert not any(e["type"] == "vision" for e in t.r.trace)


def test_competition_rejects_switch_before_any_motion(tour):
    tour.n.enable_station_ops = True
    res = tour.n._execute_mission(tour.goal)
    assert not res.success and "比赛档 stations-* 禁止启用纯纠偏开关" in res.message
    assert not tour.legs and not tour.wire


@pytest.mark.parametrize("fault", ["vision", "tf", "rings", "turntable", "ops", "yaw"])
def test_align_preflight_never_drives_on_bad_inputs(tour, fault):
    t = tour
    if fault == "vision": t.n.enable_visual_align = False
    if fault == "tf": t.n.publish_map_to_odom = False
    if fault in ("rings", "turntable"): t.r.store.paths[fault].write_text("{}")
    if fault == "ops": t.n._ops_corrector.cfg.enabled = False
    if fault == "yaw": t.n._ops_corrector.cfg.correct_yaw = False
    assert not t.n._execute_mission(t.goal).success
    assert not t.legs and not t.wire


def test_abort_stops_issued_axes_and_records_failed_leg(tour):
    t = tour
    def abort(stage):
        t.n.arm_executor._sent[1] = t.r.time
        raise RuntimeError("operator stop")
    t.n.station_ops.run_align_only = abort
    res = t.n._execute_mission(t.goal)
    assert not res.success and "operator stop" in res.message
    assert t.wire == [(3, 1, 0)] and not t.n.arm_executor._sent
    assert not json.loads(t.report.read_text(encoding="utf8"))["legs"][-1]["ok"]


@pytest.fixture
def active_r1(r1_tour):
    n = r1_tour.n
    n._workcell_poses = mn.alignment_views(n._poses_path, n._read_arm_state())
    n._active_align_only = True
    return r1_tour


@pytest.mark.parametrize("op,axis,target", [(20, 0, 0), (20, 1, 0), (9, 0, 1900), (28, 2, 100), (2, 3, 7000)])
def test_align_wire_guard_blocks_grip_tray_and_other_axes(active_r1, op, axis, target):
    with pytest.raises(mn.DriveError, match="纯纠偏"):
        active_r1.n._send_arm_cmd(op, axis, target)
    assert not active_r1.wire


@pytest.mark.parametrize("target", [1000, 5000, 6999, 8500, 9998, 10001, 10003])
def test_r1_rejects_unlisted_z(active_r1, target):
    with pytest.raises(mn.DriveError, match="纯纠偏仅允许在安全跑图位与两套观测位高度间移动"):
        active_r1.n._send_arm_cmd(2, 0, target)
    assert not active_r1.wire


def test_r1_hard_floor_overrules_an_invalid_saved_height(active_r1):
    n = active_r1.n
    n._workcell_poses.travel.z = 69.99
    with pytest.raises(mn.DriveError, match="纯纠偏仅允许在安全跑图位与两套观测位高度间移动"):
        n._send_arm_cmd(2, 0, 6999)
    assert not active_r1.wire


@pytest.mark.parametrize("target", [7000, 9999, 10000])
def test_r1_feedback_one_tick_high_does_not_veto_saved_z(active_r1, target):
    active_r1.r.arm_pose["z"] = (target + 1) / 100.
    assert active_r1.n._send_arm_cmd(2, 0, target)[0]
    assert active_r1.wire == [(2, 0, target)]
