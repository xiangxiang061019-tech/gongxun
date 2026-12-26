"""Layer 88. Independent field/optics checks and simulated OPS + four wheels."""
import math
from dataclasses import asdict
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor
from r1_mission.drive_plan import Pose, distance
from r1_mission.fast_route import plan_fast
from r1_mission.field_layout import default_layout, dynamic_field, locations
from r1_mission.hand_eye import HandEye
from r1_mission.ring_assist import RingTarget, check_envelope, transformed_uv
from r1_mission.station_calibration import FIXED, StationStore, view_pose
from r1_mission.station_nudge import MotionError, body_target, displacement
from r1_mission.station_ops import StationOpsRunner
from r1_mission.station_runtime import preflight
from r1_mission.station_session import StationSession
from r1_mission.workcell_config import update_file
from r1_mission.workcell_geometry import preview
from test_hand_eye_r53 import Bench
from test_station_plant import SampledRig

DEPTH = 215.
SIDE = math.sqrt(274.7**2-DEPTH**2)
STEP = math.sqrt(264.**2-DEPTH**2)-SIDE


def scene88(path, *, depth=DEPTH, center=SIDE-150., mirror=1., angle=0.):
    b = Bench(path)
    p = b.p
    p.limits["x"]["max_limit"] = 88.
    p.place_view.x, p.place_view.r = 20., 90.
    p.below_grab.enabled = False
    p.ring_shift_reobserve = False  # Archived rig supplies no post-shift camera frame.
    p.tray_turntable.settle_s = .05
    p.grip_settle_s = .01
    c, s = math.cos(angle), math.sin(angle)
    def pixel(x, y, scale=2.5):
        return [960.+scale*(c*x-s*y), 540.+scale*(s*x+c*y)]
    p.hand_eye = asdict(HandEye(*pixel(-center, depth), 180., 2.5, -math.pi+angle, 1, 125.))
    b.store = StationStore(path/"r1_mission/station_align.json", path/"r1_vision/ring_station.json")
    for layer in ("rings", "stacking", "turntable"):
        if layer == "turntable":
            b.store.reference(layer, view_pose(p, layer), [(960., 540.)], radius=375.)
            matrix = dict(turntable=dict(image_to_body_mm=[[.4, 0.], [0., -.4]]))
        else:
            points = [pixel(q, 0., 3. if layer == "stacking" else 2.5) for q in (-150., 0., 150.)]
            b.store.reference(layer, view_pose(p, layer), points)
            scale = 3. if layer == "stacking" else 2.5
            # Preserve exact analytic optics in this independent sub-micron
            # comparison. The station writer normally rounds the affine to 6 dp.
            matrix = dict(reference=dict(ring_centers_px=points,
                          image_to_station_affine=[[c/scale, s/scale], [s/scale, -c/scale]]),
                          correction_calibration=dict(
                          chassis_image_to_motion=[[-1., 0., 0.], [0., -mirror, 0.], [0., 0., -mirror]]))
        update_file(b.store.paths[layer], dict(matrix, micro_calibration=dict(complete=True)))
        p.visual_docs[layer] = b.store.read(layer)
    b.field = dynamic_field(default_layout())
    return b


def station(stage):
    return locations(default_layout())[stage.rsplit("_", 1)[0]]


def flight(b):
    cps = [NS(stage=k, x=station(k).x, y=station(k).y, yaw_deg=math.degrees(station(k).yaw)) for k in FIXED]
    preflight(NS(enable_visual_align=True, publish_map_to_odom=True, drive=NS(field=b.field),
                 mission=NS(checkpoints=cps), _station_store=b.store,
                 _ops_corrector=NS(cfg=NS(enabled=True, correct_yaw=True))), b.p)


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("mirror,angle", [(1., 0.), (-1., .16), (1., -.22)])
def test_shortest_and_measured_rigid_body(tmp_path, stage, mirror, angle):
    b = scene88(tmp_path, mirror=mirror, angle=angle)
    b.p.ring_comfort = False  # Archived shortest-step profile
    p, origin, stacked = b.p, station(stage), stage == "STORAGE_2"
    ring = RingTarget(p, 3, stacked)
    assert ring.model.inverse(*ring.uv)[0] == pytest.approx(94.7)
    assert ring.direct_hit() is None
    plan = ring.plan(stage, b.field, origin, origin, origin)
    assert plan["step_mm"] == pytest.approx(STEP)
    assert plan["x"] == pytest.approx(84.) and plan["z"] == (98. if stacked else 22.)
    assert math.hypot(SIDE+STEP+.001, DEPTH)-180. > 84.
    # OPS stopped past the nominal goal, with side and heading errors.
    dx, dy, yaw = STEP-.41, -mirror*.55, .055
    actual = body_target(origin, dx, dy, yaw)
    result = ring.plan(stage, b.field, origin, origin, actual, measured_only=True)
    # Calculate the physical world-to-current-body coordinates independently.
    world = (.075, 1.350) if stage.startswith("ROUGH") else (1.350, 2.325)
    def relative(pose):
        return 1000.*(complex(*world)-complex(pose.x, pose.y))*complex(math.cos(pose.yaw), -math.sin(pose.yaw))
    q = relative(actual)-relative(origin)
    assert relative(origin).real == pytest.approx(-150.)
    corrected = complex(SIDE-q.real, -DEPTH+mirror*q.imag)
    assert result["x"] == pytest.approx(abs(corrected)-180., abs=1.e-8)
    assert result["r"] == pytest.approx(180.+math.degrees(math.atan2(corrected.imag, corrected.real)))
    assert 2 <= result["x"] <= 84. and result["step_mm"] == 0.
    assert result["x"] != pytest.approx(plan["x"])
    assert ring.plan(stage, b.field, origin, origin, actual)["reach"] == "direct"
    # Positive forward moves the static target toward -X_body, on both maps.
    for sign in (-1, 1):
        after = transformed_uv(p, stage, 3, origin, ring.uv, (sign*10., 0., 0.))
        assert ring.model.inverse(*after)[0] == pytest.approx(math.hypot(SIDE+sign*10., DEPTH)-180.)


def test_positive_and_reuse_measured_position(tmp_path):
    b = scene88(tmp_path, center=150.-SIDE)
    b.p.ring_comfort = False  # Archived shortest-step profile
    o = station("ROUGH_1")
    ring = RingTarget(b.p, 1)
    args = "ROUGH_1", b.field, o, o
    assert ring.plan(*args, o)["step_mm"] == pytest.approx(-STEP)
    # Find the nearest solution from a displaced car, not from zero.
    prior = body_target(o, -40.)
    hit = ring.plan(*args, prior)
    assert hit["step_mm"] == pytest.approx(40.-STEP)
    assert hit["shift_target_mm"] == pytest.approx(-STEP)
    assert RingTarget(b.p, 2).plan(*args, prior)["step_mm"] == 0.


def test_inner_radius_angle_limits_and_margin(tmp_path):
    b = scene88(tmp_path, depth=170., center=0.)
    p, o = b.p, station("STORAGE_1")
    args = "STORAGE_1", b.field, o, o, o
    hit = RingTarget(p, 2).plan(*args)
    assert abs(hit["step_mm"]) == pytest.approx(math.sqrt(182.**2-170.**2))
    p.limits["r"]["max_limit"] = 120.
    hit = RingTarget(p, 3).plan(*args)
    assert hit["r"] == pytest.approx(118.)
    assert hit["step_mm"] == pytest.approx(170.*math.tan(math.radians(28.))-150.)
    p.limits["r"].update(min_limit=60., max_limit=180.)
    assert RingTarget(p, 1).plan(*args)["r"] == pytest.approx(62.)
    p.limits["x"]["max_limit"] = math.hypot(150.,170.)-180.+1.
    assert RingTarget(p, 3).direct_hit() is None
    p.assist_margin_mm = .5
    assert RingTarget(p, 3).direct_hit()["reach"] == "direct"
    p.assist_margin_mm = -1.
    with pytest.raises(ValueError, match="余量"):
        RingTarget(p, 1)


def test_rejects_insufficient_range_and_inconsistent_mapping(tmp_path):
    b = scene88(tmp_path, center=250.)
    with pytest.raises(ValueError, match="200 mm"):
        flight(b)
    assert "error" in preview(b.p)["3"]
    b.p.visual_docs["rings"]["correction_calibration"]["chassis_image_to_motion"][0][0] = 1.
    assert "方向" in preview(b.p)["3"]["error"]
    b.p.visual_docs["rings"]["correction_calibration"].clear()
    assert "error" in preview(b.p)["3"]


def test_swept_path_blocks_preflight_and_arrival(tmp_path):
    b = scene88(tmp_path)
    b.p.ring_comfort = False  # Archived shortest-step profile
    flight(b)
    assert preview(b.p)["3"]["step_mm"] == pytest.approx(STEP)
    layout = default_layout()
    layout["obstacles"] = [dict(id="stop", x_mm=310., y_mm=1365., diameter_mm=20.)]
    b.field = dynamic_field(layout)
    assert b.field.clearance(station("ROUGH_1")) >= .004
    with pytest.raises(ValueError, match="净空"):
        flight(b)
    assert "净空" in preview(b.p, layout=layout)["3"]["error"]
    assert "error" not in preview(b.p, True, layout=layout)["3"]
    r, session, runner = attach(b, tmp_path, "ROUGH_1")
    with pytest.raises(ValueError, match="净空"):
        runner._arrive("ROUGH_1")
    assert not r.motion_log and not any(op == 28 for op, _, _ in b.calls)


@pytest.mark.parametrize("stage", FIXED)
def test_bounds_in_body_axes(stage):
    o = station(stage)
    for sign in (-1, 1):
        check_envelope(o, body_target(o, sign*220., 0., 0.))
        for delta in ((sign*220.01, 0., 0.), (0., sign*170.01, 0.), (0., 0., sign*12.01)):
            with pytest.raises(MotionError):
                check_envelope(o, body_target(o, *delta))


def attach(b, root, stage, *, phase=.035, delay=.2, gain=.992, efficiency=(1.,)*4):
    r = SampledRig(root/"plant", stage, phase=phase, delay=delay,
                   gain=(gain, 1.45, 1.01), efficiency=efficiency)
    r.nominal = r.true = r.target = station(stage)
    r.field = b.field
    r.readings.clear()
    r.update_odom()
    r.setup()
    # Static exposure at the aligned reference, then a delayed four-wheel plant.
    pts = b.p.visual_docs[r.layer]["reference"]["ring_centers_px"]
    r.camera = lambda: dict(layer=r.layer, detected=True, partial=False, stable=True,
                            centres=pts, stamp_ns=round(r.time*1.e9), captured=r.time, radius_px=375.)
    b.grip = dict(online=True, moving=False, pos=2401, err=0)
    b.timeline = []
    def read_grip():
        return dict(b.grip, rx_mono=r.time), dict(active=False, captured_mask=7, open_raw=2401)
    def axes():
        return {k: dict(row, rx_mono=r.time) for k, row in b.axes.items()}
    def send(op, axis, value, speed, accel):
        assert not any(r.vel_out)
        b.timeline.append(("arm", op, axis, value))
        if op == 20:
            b.grip["pos"] = 2401 if axis == 2 else 1051
        r.advance(.02)
        return b.send(op, axis, value, speed, accel)
    b.arm = ArmWorkcellExecutor(b.p, send, axes, read_grip, now_fn=lambda: r.time, sleep_fn=lambda dt: r.advance(max(.0001, dt)))
    publish = r.drive._command
    def checked_command(item, values):
        if any(values):
            assert values[1:] == (0., 0.)
            assert b.axes["0"]["pos"] >= b.p.auto_safe_z and -.5 <= b.axes["1"]["pos"] <= 4.
            assert b.axes["1"]["target"] == 2.
            assert b.grip["pos"] == 2401
            b.timeline.append(("drive", *values))
        publish(item, values)
    r.drive._command = checked_command
    session = StationSession(stage, r.nominal, motion=r.drive, arm=b.arm, store=b.store,
                             poses=lambda: b.p, position=axes, wait_arm=r.wait_arm,
                             vision=r.mode, read_frame=lambda layer: r.captured, event=r.trace.append,
                             update=r.update)
    runner = StationOpsRunner.__new__(StationOpsRunner)
    runner.arm, runner.session_factory = b.arm, lambda _: session
    runner.place_ok = runner.grab_ok = 0
    runner._log = runner._emit_progress = lambda *a: None
    return r, session, runner


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("assist", [True, False])
def test_real_runner_and_departure(tmp_path, stage, assist):
    b = scene88(tmp_path, **({} if assist else dict(depth=200., center=0.)))
    b.p.ring_comfort = False  # Archived shortest-step profile
    r, session, runner = attach(b, tmp_path, stage)
    batch = NS(batch_index=int(stage[-1]), rough_rings=(3, 2, 1), storage_rings=(3, 2, 1),
               stacked=stage == "STORAGE_2")
    rough = stage.startswith("ROUGH")
    (runner.run_rough_station if rough else runner.run_storage_station)(batch)
    assert (runner.place_ok, runner.grab_ok) == (3, 3 if rough else 0)
    assert b.calls.count((2, 0, 9800 if batch.stacked else 2200)) == (6 if rough else 3)
    assert not any(r.vel_out) and not any(r.motor.sent)
    # Use the original F429 route planner and validator with the measured
    # stop, including the final direct-pivot return-to-start connection.
    nxt, goal = {
        "ROUGH_1": ("STORAGE_1", station("STORAGE_1")),
        "ROUGH_2": ("STORAGE_2", station("STORAGE_2")),
        "STORAGE_1": ("RAW_PICK_2", station("RAW_PICK_2")),
        "STORAGE_2": ("RETURN_TO_START", Pose(.15, .15, math.pi/2)),
    }[stage]
    leg = plan_fast(None, b.field, r.nominal, goal, nxt, f429=True, speed_scale=.75)
    leg.validate(b.field, r.read().pose)
    shifts = [e for e in r.trace if e["type"] == "ring_shift"]
    if not assist:
        assert not r.motion_log and not shifts
        return
    assert shifts and r.motion_log
    assert all(v[1:] == (0., 0.) for _, v in r.motion_log)
    assert shifts[0]["forward_mm"] == pytest.approx(STEP)
    assert shifts[-1]["reason"].startswith("离站")
    assert all(e["min_clearance_mm"] >= 4. for e in shifts)
    assert len([e for e in shifts if not e["trim"]]) == 2  # One reach, one departure.
    hits = [e for e in r.trace if e["type"] == "ring_target"]
    assert len(hits) == (6 if rough else 3)
    assert hits[0]["x"] == pytest.approx(math.hypot(SIDE+shifts[-2]["measured"][0], DEPTH)-180.)
    assert 2. <= hits[0]["x"] <= 84. and hits[0]["x"] != pytest.approx(94.7)
    assert (2, 1, round(hits[0]["x"]*100)) in b.calls
    assert distance(r.read().pose, r.nominal) <= .015
    assert r.field.permits(r.read().pose, r.nominal, .004)
    assert r.trace[-1]["type"] == "ring_departure"
    assert b.arm._position() == vars(b.p.travel)


def test_raise_retract_abort_and_postcheck(tmp_path):
    b = scene88(tmp_path)
    r, s, runner = attach(b, tmp_path, "ROUGH_2")
    runner._arrive("ROUGH_2")
    b.axes["0"].update(pos=22., target=22.)
    b.axes["1"].update(pos=51., target=51.)
    b.timeline.clear()
    b.grip["pos"] = 1051
    with pytest.raises(RuntimeError, match="空爪"):
        s.resolve_ring(3)
    assert not r.motion_log
    b.grip["pos"] = 2401
    s.resolve_ring(3)
    assert b.timeline[0][1:3] == (2, 0) and b.timeline[0][-1] >= 12500
    assert b.timeline[1] == ("arm", 2, 1, 200)
    assert b.timeline[2][0] == "drive"
    with pytest.raises(MotionError, match="禁止抓放"):
        RingTarget(b.p, 3).plan(s.stage, r.field, r.nominal, r.nominal,
                                body_target(r.nominal, -2.), measured_only=True)


@pytest.mark.parametrize("fault", ["x", "z", "grip", "target", "ops"])
def test_loss_of_lock_while_driving_stops_before_transfer(tmp_path, fault):
    b = scene88(tmp_path)
    r, s, runner = attach(b, tmp_path, "ROUGH_1")
    runner._arrive(s.stage)
    publish = r.drive._command
    def trip(item, values):
        publish(item, values)
        if any(values):
            if fault == "x":
                b.axes["1"]["pos"] = 4.01
            elif fault == "z":
                b.axes["0"]["pos"] = b.p.auto_safe_z-.01
            elif fault == "target":
                b.axes["2"]["target"] += .01
            elif fault == "grip":
                b.grip["moving"] = True
            else:
                r.block = "OPS lost"
    r.drive._command = trip
    with pytest.raises(RuntimeError):
        s.resolve_ring(3)
    if fault == "grip":
        assert 0. < r.motion_log[-1][0]-r.motion_log[0][0] <= .15+1.e-8
    else:
        assert len(r.motion_log) == 1
    assert not any(r.vel_out) and not any(op == 28 for op, _, _ in b.calls)


@pytest.mark.parametrize("sign,idx", [(1., 1), (-1., 3)])
def test_total_shift_cap_even_across_opposite_ends(tmp_path, sign, idx):
    o = station("ROUGH_1")
    center = -sign*(math.sqrt(264.**2-DEPTH**2)-150.+200.)
    b = scene88(tmp_path, center=center)
    target = RingTarget(b.p, idx)
    for prior in (0., -sign*199.):
        hit = target.plan("ROUGH_1", b.field, o, o, body_target(o, prior))
        assert hit["shift_target_mm"] == pytest.approx(sign*200.)
        assert hit["step_mm"] == pytest.approx(sign*200.-prior)
        assert hit["x"] == 84.
    with pytest.raises(MotionError):
        target.plan("ROUGH_1", b.field, o, o, body_target(o, sign*200.01))
    b.p.hand_eye["u_O"] += sign*.025  # extra 0.01 mm required
    with pytest.raises(ValueError, match="200 mm"):
        RingTarget(b.p, idx).plan("ROUGH_1", b.field, o, o, o)


def test_obstacle_between_two_clear_endpoints(tmp_path):
    b = scene88(tmp_path, center=math.sqrt(264.**2-DEPTH**2)-150.+185.)
    o = station("ROUGH_1")
    prior, end = body_target(o, 195.), body_target(o, -185.)
    target = RingTarget(b.p, 3)
    assert target.plan("ROUGH_1", b.field, o, o, prior)["step_mm"] == pytest.approx(-380.)
    layout = default_layout()
    layout["obstacles"] = [dict(id="middle", x_mm=310., y_mm=1200., diameter_mm=15.)]
    field = dynamic_field(layout)
    assert min(map(field.clearance, (prior, end))) > .004 and field.clearance(o) < .004
    with pytest.raises(ValueError, match="扫掠净空"):
        target.plan("ROUGH_1", field, o, o, prior)


@pytest.mark.parametrize("length", [8., 185.])
def test_long_approach_or_legal_direct_departure(tmp_path, length):
    b = scene88(tmp_path, center=math.sqrt(264.**2-DEPTH**2)-150.+length)
    b.p.ring_comfort = False  # Archived shortest-step profile
    r, s, runner = attach(b, tmp_path, "STORAGE_1")
    runner._arrive(s.stage)
    hit = s.resolve_ring(3)
    assert 2. <= hit["x"] <= 84. and hit["shift_target_mm"] == pytest.approx(-length, abs=.75)
    drive_count = len(r.motion_log)
    s.travel()
    assert (len(r.motion_log) == drive_count) == (length < 12.)
    assert distance(r.read().pose, r.nominal) <= .015
    assert not any(r.vel_out) and all(v[1:] == (0., 0.) for _, v in r.motion_log)


@pytest.mark.parametrize("stuck", [False, True])
def test_measured_stop_short_trim_or_abort(tmp_path, stuck):
    b = scene88(tmp_path)
    b.p.ring_comfort = False  # Archived shortest-step profile
    r, s, runner = attach(b, tmp_path, "ROUGH_1")
    runner._arrive(s.stage)
    move = r.drive.move_forward
    calls = []
    def short(step, *, fine):
        calls.append((step, fine))
        if not fine:
            return move(step+1.25)
        if not stuck:
            return move(step, fine=True)
    r.drive.move_forward = short
    if stuck:
        with pytest.raises(MotionError, match="禁止抓放"):
            s.resolve_ring(3)
        assert len(calls) == 3
    else:
        hit = s.resolve_ring(3)
        assert 2. <= hit["x"] <= 84.
        assert len(calls) == 2
    assert calls[0] == (pytest.approx(STEP), False)
    assert all(-4. <= step < 0 and fine for step, fine in calls[1:])
    assert not any(r.vel_out) and not any(op == 28 for op, _, _ in b.calls)


def test_parked_fix_enables_direct_without_driving(tmp_path):
    b = scene88(tmp_path, center=math.sqrt(266.05**2-DEPTH**2)-150.)
    r, s, runner = attach(b, tmp_path, "ROUGH_1")
    runner._arrive(s.stage)
    wait = r.drive.wait
    def wait_with_drift(*args, **kw):
        pose = wait(*args, **kw)
        return body_target(pose, -.2) if s._ring_lock else pose
    r.drive.wait = wait_with_drift
    hit = s.resolve_ring(3)
    assert not r.motion_log and 84. < hit["x"] <= 86.


def test_stacked_nonzero_differential_then_pick_back(tmp_path):
    b = scene88(tmp_path)
    r, s, runner = attach(b, tmp_path, "STORAGE_2")
    runner._arrive(s.stage, stacked=True)
    ref = b.p.visual_docs["stacking"]["reference"]["ring_centers_px"]
    pixels = [(x+2.4, y-1.2) for x, y in ref]  # top plane = 3 px/mm
    s.begin_ring_work(True, pixels)
    hit = s.resolve_ring(3)
    dx, dy, yaw = displacement(s._ring_origin, r.read().pose)
    assert dy == pytest.approx(0.) and yaw == pytest.approx(0.)
    assert hit["x"] == pytest.approx(math.hypot(SIDE+.8+dx, DEPTH+.4)-180.)
    assert 2. <= hit["x"] <= 84.
    b.arm.pick_ring_to_tray(3, 0, stacked=True, ring_hit=hit)
    assert (2, 0, 9800) in b.calls and (2, 1, round(hit["x"]*100.)) in b.calls
    s.travel()
    assert r.trace[-1]["type"] == "ring_departure" and not any(r.vel_out)


@pytest.mark.parametrize("change", ["ring_calibration", "stack_calibration", "eye", "height", "margin"])
def test_no_transfer_across_changed_geometry(tmp_path, change):
    b = scene88(tmp_path)
    r, s, runner = attach(b, tmp_path, "STORAGE_2")
    runner._arrive(s.stage, stacked=True)
    raw = dict(place_view=vars(b.p.place_view), hand_eye=b.p.hand_eye, auto_safe_z=b.p.auto_safe_z,
               assist_margin_mm=2., **b.p.work_z)
    s._poses = lambda: raw
    s._check_saved()
    if change.endswith("_calibration"):
        key = "rings" if change.startswith("ring") else "stacking"
        update_file(b.store.paths[key], dict(calibrated_view_pose=dict(z=124.99)))
    elif change == "eye":
        raw.update(hand_eye={})
    elif change == "height":
        raw["ground_layer2_z"] += .01
    else:
        raw["assist_margin_mm"] = .2
    with pytest.raises(ValueError, match="已变更"):
        s.resolve_ring(3)
    assert not r.motion_log and not any(op == 28 for op, _, _ in b.calls)


def test_analytic_minimum_against_independent_half_mm_search(tmp_path):
    """Cover both R senses, clipped intervals, nonzero prior, and angle wrap."""
    import random
    gen = random.Random(3588)
    b = scene88(tmp_path)
    b.p.ring_comfort = False  # Archived shortest-step profile
    o = station("ROUGH_2")
    counts = dict(direct=0, assist=0, blocked=0)
    for _ in range(96):
        center = gen.uniform(-250., 250.)
        depth = gen.uniform(110., 270.)
        b.p.hand_eye = asdict(HandEye(960.-2.5*center, 540.+2.5*depth, 180., 2.5,
                                      gen.uniform(-math.pi, math.pi), gen.choice((-1, 1)), 125.))
        b.p.limits["r"].update(min_limit=gen.uniform(-85., 55.), max_limit=gen.uniform(130., 330.))
        ring = RingTarget(b.p, gen.randint(1, 3))
        prior = gen.randint(-350, 350)*.5
        def xr_at(shift):
            # Independent optical projection for the unrotated synthetic rig.
            return ring.model.inverse(960.+2.5*((ring.idx-2)*150.+shift), 540.)
        def within(xr, bounds):
            x, r = xr
            lo, hi, a, z = bounds
            return lo <= x <= hi and a <= r <= z
        direct = within(xr_at(prior), ring.direct)
        samples = [abs(k*.5-prior) for k in range(-400, 401) if within(xr_at(k*.5), ring.inner)]
        try:
            result = ring.plan("ROUGH_2", b.field, o, o, body_target(o, prior))
        except ValueError as exc:
            assert not direct and not samples and "200 mm" in str(exc)
            counts["blocked"] += 1
            continue
        counts[result["reach"]] += 1
        assert direct == (result["step_mm"] == 0.)
        step = result["step_mm"]
        assert abs(prior+step) <= 200.+1.e-8
        assert (result["x"], result["r"]) == pytest.approx(xr_at(prior+step), abs=1.e-7)
        assert within((result["x"], result["r"]), ring.direct if direct else ring.inner)
        if samples:
            assert abs(step) <= min(samples)+1.e-6
    assert min(counts.values()) > 0


@pytest.mark.parametrize("order", [(1,2,3),(1,3,2),(2,1,3),(2,3,1),(3,1,2),(3,2,1)])
@pytest.mark.parametrize("stage", ["ROUGH_1", "STORAGE_2"])
def test_both_outer_rings_need_opposite_moves_all_orders(tmp_path, stage, order):
    b = scene88(tmp_path, depth=235., center=0.)
    # The operator's travel pose is legal but not itself a shift interlock.
    b.p.travel.x = 6.
    b.p.travel.z = b.p.limits["z"]["safe"]+1.
    r, s, runner = attach(b, tmp_path, stage)
    stacked = stage == "STORAGE_2"
    batch = NS(batch_index=int(stage[-1]), rough_rings=order, storage_rings=order, stacked=stacked)
    (runner.run_storage_station if stacked else runner.run_rough_station)(batch)
    hits = [e for e in r.trace if e["type"] == "ring_target"]
    assert [e["ring"] for e in hits] == list(order)*(1 if stacked else 2)
    assert all(0. <= h["x"] <= 86. for h in hits)
    shifts = [e for e in r.trace if e["type"] == "ring_shift" and not e["trim"]]
    assert len(shifts) == (3 if stacked else 5)
    assert all(not item["reason"].startswith("2 ") for item in shifts)
    assert all(first["forward_mm"]*last["forward_mm"] < 0. for first, last in zip(shifts, shifts[1:]))
    for h in hits:
        dx, dy, yaw = h["measured"]
        assert dy == pytest.approx(0.) and yaw == pytest.approx(0.)
        assert h["x"] == pytest.approx(math.hypot((h["ring"]-2)*150.+dx, 235.)-180.)
        if h["ring"] != 2:
            assert 2. <= h["x"] <= 84.
    assert all(v[1:] == (0., 0.) for _, v in r.motion_log)
    assert r.trace[-1]["distance_mm"] <= 15.
    assert b.arm._position() == vars(b.p.travel) and not any(r.vel_out)


@pytest.mark.parametrize("phase", [0., .005, .015, .025, .035, .045])
@pytest.mark.parametrize("delay,gain,stage,signed", [(.15,.96,"ROUGH_1",-17.78),
                                                    (.18,1.02,"STORAGE_1",84.13),
                                                    (.20,.992,"ROUGH_2",185.48),
                                                    (.22,1.03,"STORAGE_2",-128.01)])
def test_timing_and_one_slow_wheel(tmp_path, phase, delay, gain, stage, signed):
    sign = math.copysign(1., signed)
    center = -sign*(math.sqrt(264.**2-DEPTH**2)-150.+abs(signed))
    b = scene88(tmp_path, center=center)
    b.p.ring_comfort = False  # Archived shortest-step profile
    r, s, runner = attach(b, tmp_path, stage, phase=phase, delay=delay,
                          gain=gain, efficiency=(.992, 1., 1., 1.))
    runner._arrive(stage, stacked=stage=="STORAGE_2")
    hit = s.resolve_ring(1 if signed > 0 else 3)
    shifts = [e for e in r.trace if e["type"] == "ring_shift"]
    assert shifts[0]["forward_mm"] == pytest.approx(signed)
    assert 2. <= hit["x"] <= 84. and len(shifts) <= 3
    dx, dy, yaw = displacement(s._ring_origin, r.read().pose)
    assert hit["shift_target_mm"] == pytest.approx(dx) and abs(dx) < 200.
    assert abs(dy) <= 3. and abs(yaw) <= .75
    # From the default map both rows lie 235 mm to the right of the OPS
    # centre. Check the measured heading and lateral error independently.
    q = complex(sign*150., -235.)
    dq = (q-complex(dx,dy))*complex(math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)))-q
    optics = complex(center-sign*150.-dq.real, -DEPTH+dq.imag)
    assert hit["x"] == pytest.approx(abs(optics)-180.)
    assert hit["r"] == pytest.approx(180.+math.degrees(math.atan2(optics.imag, optics.real)))
    s.travel()
    assert distance(r.read().pose, r.nominal) <= .015 and r.min_true_clearance >= .004
    assert all(v[1:] == (0.,0.) for _,v in r.motion_log)
    assert not any(r.vel_out) and not any(r.motor.sent)


@pytest.mark.parametrize("invalid", ["preview", "planned", "ring", "layer", "z", "reserve"])
def test_arm_never_uses_a_plan_or_mismatched_solution(tmp_path, invalid):
    b = scene88(tmp_path)
    r, s, runner = attach(b, tmp_path, "ROUGH_2")
    runner._arrive(s.stage)
    hit = s.resolve_ring(2)
    if invalid == "preview":
        hit = preview(b.p)["2"]
    elif invalid == "planned":
        hit.update(reach="assist", step_mm=-10.)
    elif invalid == "ring":
        hit.update(ring_id=3)
    elif invalid == "layer":
        hit.update(stacked=True)
    elif invalid == "z":
        hit["z"] += .01
    else:
        hit["x"] = 86.01
    before = b.calls[:]
    for action in (lambda: b.arm.pick_ring_to_tray(2, 0, ring_hit=hit),
                   lambda: b.arm.place_tray_to_ring(0, 2, ring_hit=hit)):
        with pytest.raises(ValueError, match="禁止抓放"):
            action()
    assert b.calls == before and not r.motion_log


@pytest.mark.parametrize("stage", FIXED)
@pytest.mark.parametrize("mirror", [-1., 1.])
def test_derive_sign_from_station_calibration_not_a_fabricated_matrix(tmp_path, stage, mirror):
    angle = .21
    b = scene88(tmp_path, mirror=mirror, angle=angle)
    b.p.ring_comfort = False  # Archived shortest-step profile
    o = station(stage)
    # Independent fixed map geometry and a rotated, optionally reflected
    # orthographic camera. Fit with the unchanged micro-calibration solver.
    world = ([complex(.075, y) for y in (1.05, 1.20, 1.35)] if stage.startswith("ROUGH")
             else [complex(x, 2.325) for x in (1.05, 1.20, 1.35)])
    def photo(pose):
        points = []
        for w in world:
            q = 1000.*(w-complex(pose.x, pose.y))*complex(math.cos(pose.yaw), -math.sin(pose.yaw))
            image = complex(960., 540.) + 2.5*complex(math.cos(angle), math.sin(angle))*complex(
                -q.real, mirror*(q.imag+235.))
            points.append([image.real, image.imag])
        return points
    view = view_pose(b.p, "rings")
    ref = photo(o)
    b.store.reference("rings", view, ref)
    moves = [(22.,0.,0.), (0.,-16.,0.), (0.,0.,2.5)]
    samples = [(photo(body_target(o, *d)), d) for d in moves]
    b.store.solve("rings", view, samples, b.store.read("rings"), origin=ref)
    b.p.visual_docs["rings"] = b.store.read("rings")
    ring = RingTarget(b.p, 3, stage=="STORAGE_2")
    assert ring.plan(stage, b.field, o, o, o)["step_mm"] == pytest.approx(STEP, abs=.001)
    for delta in ((40.,0.,0.), (-40.,0.,0.), (-19.,.52,.068)):
        actual = body_target(o, *delta)
        uv = transformed_uv(b.p, stage, 3, o, ring.uv, displacement(o, actual))
        assert uv == pytest.approx(photo(actual)[2], abs=.001)
    hit = ring.plan(stage, b.field, o, o, actual, measured_only=True)
    assert (hit["x"], hit["r"]) == pytest.approx(ring.model.inverse(*photo(actual)[2]), abs=.001)
