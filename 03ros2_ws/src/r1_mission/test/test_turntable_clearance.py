"""Measured RAW offsets on the live raster. Exercise OPS, camera and the real station loop."""
import json
import math
from types import SimpleNamespace as NS

import pytest

from r1_mission.drive_plan import SWEEP_MARGIN, Pose, distance
from r1_mission.field_layout import default_layout, dynamic_field, locations
from r1_mission.station_calibration import FIXED, RAW
from r1_mission.station_nudge import (
    MotionError, body_target, displacement, safe_target, turntable_clearance, turntable_limit_x,
    TURNTABLE_PLAN_CLEARANCE_M,
)
from r1_mission.station_ops import StationOpsRunner
from test_align_only import STAGES, tour, r1_tour
from test_station_closed_loop import Rig
from test_station_plant import SampledRig
from test_bench_health import setup_station, run


def disk_frame(r):
    # The 155405 camera already sees the entire disk at ex=-83 mm.
    dx, dy, _ = displacement(r.true, r.target)
    return dict(layer="turntable", detected=True, partial=False, stable=True,
                centres=((960.+dx/.4, 540.-dy/.4),), stamp_ns=round(r.time*1e9),
                captured=r.time, radius_px=375.)


def raw_rig(path, stage=RAW[0], *, ex=-83., ey=-26.6, gain=1.45, phase=.035,
            delay=.20, initial_x=2.145, plant=SampledRig):
    r = plant(path, stage, delay=delay, gain=(1., gain, 1.),
              **(dict(phase=phase) if plant is SampledRig else {}))
    layout = default_layout()
    r.field = dynamic_field(layout)
    r.nominal = locations(layout)["RAW_PICK"]
    r.true = r.nominal._replace(x=initial_x)
    r.target = body_target(r.true, ex, ey)
    r.min_true_clearance = math.inf
    r.readings.clear()
    r.trajectory.clear()
    r.update_odom()
    r.setup()
    r.camera = lambda: disk_frame(r)
    return r


def test_project_only_disk_normal_keep_full_lane_and_heading(tmp_path):
    r = raw_rig(tmp_path)
    p, f = r.nominal, r.field
    assert f.clearance(p) == pytest.approx(.100)
    assert SWEEP_MARGIN == .004 and TURNTABLE_PLAN_CLEARANCE_M == .014
    assert f.clearance(p._replace(x=2.176)) == pytest.approx(.004)
    target = safe_target(f, p, r.target, turntable=True)
    assert target.y == pytest.approx(1.117) and target.yaw == p.yaw
    assert p.x < target.x < r.target.x and target.x == pytest.approx(turntable_limit_x(f))
    assert f.sweep_clearance(p, target) >= .014
    retreat = p._replace(x=p.x-.050)
    assert safe_target(f, p, retreat, turntable=True) == retreat
    with pytest.raises(MotionError, match="扫掠"):
        safe_target(f, p, p._replace(x=2.195), exact=True, turntable=True)


@pytest.mark.parametrize("stage,gain,phase", [
    ("RAW_PICK_1", 1.45, .035), ("RAW_PICK_2", 2.5, 0.),
    ("RAW_PICK_1", .9, .045), ("RAW_PICK_2", 1., .025),
])
def test_155405_stop_at_disk_limit_then_recenter(tmp_path, stage, gain, phase):
    r = raw_rig(tmp_path, stage, gain=gain, phase=phase)
    result = r.session.align_station()
    initial = next(e for e in r.trace if e["type"] == "residual")
    assert (initial["ex"], initial["ey"]) == pytest.approx((-83., -26.6))
    event = next(e for e in r.trace if e["type"] == "aligned")
    assert result.aligned and result.radial_clamped and event["radial_clamped"] is True
    assert 0 < result.steps <= 4 and result.xy_mm > 4.
    assert abs(event["lane_residual_mm"]) <= 4. and abs(event["yaw_deg"]) <= .8
    assert 4. < event["radial_residual_mm"] <= 45. and event["clearance_mm"] >= 14.
    assert abs(r.true.y-r.target.y) <= .004 and r.min_true_clearance >= .014
    last = [e for e in r.trace if e["type"] == "capture"][-1]
    assert event["center_px"] == last["pixels"][0] != (960., 540.)
    assert not last["partial"] and len(set(last["stamps_ns"])) == 3
    runner = object.__new__(StationOpsRunner)
    assert runner._locked_circle(r.session, result.radius) == (*event["center_px"], 375.)
    r.session.locked_circle = None
    assert runner._locked_circle(r.session, result.radius) == (960., 540., 375.)
    r.session.travel()
    assert distance(r.read().pose, r.nominal) < .008
    assert 0.004 <= r.drive.minimum_clearance < math.inf and r.min_true_clearance >= .014
    assert not r.corrector.history and not any(r.vel_out) and not any(r.motor.sent)


@pytest.mark.parametrize("ey", [-125., -115.01])
def test_155105_refused_before_first_command(tmp_path, ey):
    r = raw_rig(tmp_path, ey=ey)
    with pytest.raises(MotionError, match="转盘径向偏差过大.*请核对地图转盘坐标或重设转盘基准") as exc:
        r.session.align_station()
    assert f"{abs(ey):.1f} mm" in str(exc.value)
    assert not r.motion_log and not any(r.vel_out) and not r.corrector.history
    assert not r.session.locked_circle and r.min_true_clearance == pytest.approx(.035)
    assert not any(e["type"] == "aligned" for e in r.trace)


@pytest.mark.parametrize("ex,ey", [(0., -10.), (-83., -10.), (-5., 50.)])
def test_unconstrained_two_axes_and_full_retreat(tmp_path, ex, ey):
    r = raw_rig(tmp_path, ex=ex, ey=ey)
    result = r.session.align_station()
    assert result.aligned and not result.radial_clamped and result.xy_mm <= 4.
    assert distance(r.target, r.true) <= .004 and result.angle_deg <= .8
    assert not r.corrector.history


@pytest.mark.parametrize("ex,ey", [(0., -26.6), (0., -45.)])
def test_must_reach_limit_before_accepting_even_when_lane_is_ready(tmp_path, ex, ey):
    r = raw_rig(tmp_path, ex=ex, ey=ey)
    result = r.session.align_station()
    assert result.radial_clamped and result.steps > 0
    assert abs(r.true.x-turntable_limit_x(r.field)) <= .00065
    assert len([e for e in r.trace if e["type"] == "capture"]) >= 2


@pytest.mark.parametrize("changes", [dict(partial=True), dict(radius_px=200.), dict(centres=()),
                                     dict(radius_px=0.), dict(stable=False)])
def test_boundary_never_waives_disk_quality(tmp_path, changes):
    r = raw_rig(tmp_path, ex=0., ey=-12., initial_x=2.164)
    r.camera = lambda: dict(disk_frame(r), **changes)
    with pytest.raises(MotionError):
        r.session.align_station()
    assert not r.motion_log and not r.session.locked_circle
    assert not any(e["type"] == "aligned" for e in r.trace)


def test_end_clear_but_lane_obstructed_is_not_radial_success(tmp_path):
    r = raw_rig(tmp_path)
    r.field.boxes.append((2.145, .990, .015, .005))
    with pytest.raises(MotionError, match="扫掠"):
        r.session.align_station()
    assert not r.motion_log and not r.session.locked_circle


def test_stop_guard_still_rejects_low_measured_clearance(tmp_path):
    r = raw_rig(tmp_path, initial_x=2.1765)
    with pytest.raises(MotionError, match="工位 OPS 刹停净空 3.50 mm 不足"):
        r.session.align_station()
    assert not r.motion_log


def test_nondefault_disk_and_dock_use_live_grid(tmp_path):
    r = raw_rig(tmp_path)
    layout = default_layout()
    layout["turntable"].update(center_x_mm=2483, diameter_mm=310)
    layout["docks"]["raw_x_mm"] = 2150
    f = dynamic_field(layout)
    p = locations(layout)["RAW_PICK"]
    goal = safe_target(f, p, body_target(p, 82., -35.), turntable=True)
    assert goal.x == pytest.approx(2.325-.14-.016)
    assert goal.y == pytest.approx(1.282)
    assert f.sweep_clearance(p, goal) >= .014
    assert turntable_clearance(f, p) == pytest.approx(.038)
    assert f.clearance(p) == pytest.approx(.035)


def test_lane_must_still_move_if_already_radially_clamped(tmp_path):
    r = raw_rig(tmp_path, ex=-65., ey=-9., initial_x=2.164)
    result = r.session.align_station()
    assert result.radial_clamped and result.steps > 0 and abs(result.lane_residual_mm) <= 4.
    assert abs(r.true.y-r.target.y) <= .004
    assert all(abs(p.x-2.164) < .001 for p in r.trajectory)
    assert r.min_true_clearance >= .014


def test_radial_exception_is_not_a_way_around_four_steps(tmp_path):
    r = raw_rig(tmp_path, initial_x=2.164, ex=-6., ey=-12.)
    first = disk_frame(r)
    r.camera = lambda: dict(disk_frame(r), centres=first["centres"])
    with pytest.raises(MotionError, match="四步后残差"):
        r.session.align_station()
    assert len([e for e in r.trace if e["type"] == "move"]) == 4
    assert not any(e["type"] == "aligned" for e in r.trace)


def test_near_disk_unverified_radius_cannot_grant_exception(tmp_path):
    r = raw_rig(tmp_path, initial_x=2.164, ex=0., ey=-10.)
    doc = r.store.read("turntable")
    doc["turntable"]["reference_radius_px"] = 0.
    r.store.paths["turntable"].write_text(json.dumps(doc), encoding="utf8")
    with pytest.raises(MotionError, match="基准半径"):
        r.session.align_station()
    assert not r.motion_log and not r.session.locked_circle


@pytest.mark.parametrize("x,mm,warn", [(2.145, 35., False), (2.160, 20., False), (2.161, 19., True)])
def test_reference_gap_in_result_and_event(tmp_path, x, mm, warn):
    r = raw_rig(tmp_path, initial_x=x)
    data = r.session.calibrate("reference")
    assert data == next(e for e in r.trace if e["type"] == "reference")
    assert data["clearance_mm"] == pytest.approx(mm)
    assert ("建议留足 ≥ 25 mm 净空或先校准地图转盘坐标" in data["message"]) == warn
    assert f"{mm:.1f} mm" in data["message"]
    assert not r.motion_log
    assert turntable_clearance(r.field, r.true) == pytest.approx(mm*.001)


@pytest.mark.parametrize("source,mm", [("bench_anchor", 19.), ("map_ops", 19.), ("nominal", 100.)])
def test_reference_uses_position_before_reanchoring(setup_station, source, mm):
    from r1_ui.station_controls import StationControls
    import threading
    n, r, advance = setup_station
    d = default_layout()
    r.field = n.drive.field = dynamic_field(d)
    r.nominal = locations(d)["RAW_PICK"]
    r.layer, r.stage = "turntable", RAW[0]
    n.target.stage = r.stage
    n.target.x, n.target.y, n.target.yaw_deg = r.nominal.x, r.nominal.y, 90.
    logs = []
    n.get_logger = lambda: NS(info=logs.append)
    r.true = r.target = r.nominal
    advance(.3)
    if source == "bench_anchor":
        run(n, "anchor")
    if source != "map_ops":
        n._ops_corrector.initialized = False
    r.true = r.true._replace(x=2.161)
    advance(.3)
    b = n._bench
    # Exercise the real progress payload and status response used by the browser.
    ui = object.__new__(StationControls)
    ui.lock = threading.RLock()
    ui.stage, ui.action, ui.job, ui.seq = r.stage, "reference", "a"*32, 0
    ui.error, ui.kind, ui.events = "", "running", []
    b.current = ui.job
    b.pub = NS(publish=ui.receive)
    del b.event
    run(n, "reference")
    b._publish(ui.job, "done", stage=r.stage)
    reply = ui.status(summary=True)
    event = next(e for e in reply["events"] if e["type"] == "reference")
    assert reply["kind"] == "done" and event["clearance_source"] == source
    assert event["clearance_mm"] == pytest.approx(mm)
    assert ("建议留足" in event["message"]) == (mm < 20.)
    assert ("估算" in event["message"]) == (source == "nominal")
    assert any("clearance_mm" in line and event["message"] in line for line in logs)
    assert not n.enabled and not any(r.vel_out) and not r.corrector.history


@pytest.mark.parametrize("already_open", [False, True])
def test_155405_eight_station_align_only(r1_tour, already_open):
    t = r1_tour
    r = t.r
    if already_open:
        r.gripper_pos = 2401
    r.drift = (0., 0., 0.)
    d = default_layout()
    d["docks"]["raw_x_mm"] = 2145  # archived 155405 alignment
    r.field = dynamic_field(d)
    points = locations(d)
    for cp in t.seq:
        if cp.stage in RAW + FIXED:
            p = points[cp.stage.rsplit("_", 1)[0]]
            cp.x, cp.y, cp.yaw_deg = p.x, p.y, math.degrees(p.yaw)
    camera = r.camera
    r.camera = lambda: disk_frame(r) if r.layer == "turntable" else camera()
    returned = []
    def leg(i, *args, **kw):
        stage = STAGES[i]
        assert stage == kw["stage"]
        t.legs.append(kw)
        if i and STAGES[i-1] in RAW:
            returned.append(distance(r.read().pose, r.nominal))
            assert returned[-1] < .008 and not any(r.vel_out)
        if stage in RAW + FIXED:
            r.stage = stage
            r.layer = "turntable" if stage in RAW else "rings"
            r.nominal = points[stage.rsplit("_", 1)[0]]
            r.true = r.nominal if stage in RAW else body_target(r.nominal, 8., -4., .2)
            r.target = body_target(r.true, -83., -26.6) if stage in RAW else r.nominal
            r.advance(.25)
        t.n.recorder.record_sample(stage=stage, phase="dock", pose=r.read().pose, velocity=r.vel,
                                   command=r.vel_out, clearance_m=r.field.clearance(r.read().pose))
        return True, ""
    t.n.drive.run = leg
    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert len(returned) == 2 and [e["stage"] for e in t.legs] == list(STAGES)
    # Layer 87 authorizes exactly OPEN at the first non-QR view.
    if already_open:
        assert all(op == 2 and axis in (0, 1, 2) for op, axis, _ in t.wire)
    else:
        assert [cmd for cmd in t.wire if cmd[0] != 2] == [(20, 2, 0)]
        assert all(axis in (0, 1, 2) for op, axis, _ in t.wire)
    assert r.gripper_pos == 2401
    doc = json.loads(t.report.read_text(encoding="utf8"))
    assert doc["summary"]["completed_checkpoints"] == 8 and doc["summary"]["status"] == "COMPLETED"
    events = doc["station_events"]
    clamped = [e for e in events if e["type"] == "aligned" and e.get("radial_clamped")]
    assert [e["stage"] for e in clamped] == list(RAW)
    assert all(abs(e["lane_residual_mm"]) <= 4. and e["clearance_mm"] >= 14.
               and e["yaw_deg"] <= .8 and 4. < e["radial_residual_mm"] <= 45. for e in clamped)
    assert [e["stage"] for e in events if e["type"] == "ops_update" and e["accepted"]] == list(FIXED)
    assert all(e["xy_mm"] <= 1.2 and e["yaw_deg"] <= .4 and "radial_clamped" not in e
               for e in events if e["type"] == "aligned" and e["stage"] in FIXED)
    assert min(e["min_clearance_mm"] for e in events if e["type"] == "move") >= 4.
