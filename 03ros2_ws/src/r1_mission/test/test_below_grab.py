"""Shared solver, calibrated executor and both competition batches. No hardware."""
from dataclasses import asdict
import json
import math
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import (ArmWorkcellExecutor, AxisPose, WorkcellPoses, SlotPose,
                                    load_workcell_poses, save_workcell_poses)
from r1_mission.below_grab import BelowGrabConfig, is_below_turntable_center, solve_below_center_xr
from r1_mission.station_ops import StationOpsRunner
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import StationAlignConfig
from r1_mission.workcell_config import calibration, read_doc
from test_station_closed_loop import Rig, VIEWS


@pytest.mark.parametrize("u,v,inside", [
    (960, 400, False), (960, 419, False), (960, 420, True), (1100, 521, True),
    (1381, 421, False), (960, 890, False), (math.inf, 501, False), (960, math.nan, False)])
def test_window(u, v, inside):
    assert is_below_turntable_center(u, v, 960., 400., 425.) is inside


ARGS = dict(obs_x_mm=25., obs_r_deg=-30., target_u=960., target_v=540.,
            px_per_mm_u=2., px_per_mm_v=3., polar_l0_mm=160., sign_x=1., sign_r=1.,
            x_min_mm=0., x_max_mm=80., r_min_deg=-60., r_max_deg=45.)


def test_polar_formula():
    assert solve_below_center_xr(960., 540., **ARGS) == (25., -30., True, "ok")
    x, r, ok, _ = solve_below_center_xr(1000., 570., **ARGS)
    assert ok and x == round(math.hypot(195., 20.) - 160., 2)
    assert r == round(-30. + math.degrees(math.atan2(20., 195.)), 2)
    x2, r2, ok, _ = solve_below_center_xr(920., 510., **dict(ARGS, sign_x=-1., sign_r=-1.))
    assert ok and (x2, r2) == (x, r)


@pytest.mark.parametrize("u,v,extra,reason", [
    (960., 705.01, {"x_max_mm": 79.99}, "x_out_of_range"),
    (1010., 540., {"r_max_deg": -28.}, "r_out_of_range"),
    (960., 0., {}, "target_behind_pivot"), (math.inf, 533., {}, "non_finite"),
    (960., 540., {"obs_r_deg": math.nan}, "non_finite"),
    (960., 540., {"px_per_mm_u": 0.}, "invalid_parameters"),
    (960., 540., {"sign_x": 2.}, "invalid_parameters")])
def test_bad_geometry(u, v, extra, reason):
    assert solve_below_center_xr(u, v, **(ARGS | extra))[2:] == (False, reason)


@pytest.mark.parametrize("key,value", [
    ("px_per_mm_u", 0), ("px_per_mm_v", -1), ("polar_l0_mm", 0), ("sign_x", 0), ("sign_r", 2),
    ("target_u", math.nan), ("grab_z_mm", 145.), ("enabled", 1), ("still_dwell_s", 0),
    ("still_px", -1), ("wait_timeout_s", math.inf), ("max_radius_ratio", 0), ("min_dv_px", -1)])
def test_bad_config(tmp_path, key, value):
    f = tmp_path / "poses.json"
    f.write_text(json.dumps({"below_grab": {key: value}}))
    with pytest.raises(ValueError):
        load_workcell_poses(f, calibration_path=tmp_path / "cal.json")


def test_readonly_migration_roundtrip(tmp_path):
    p = tmp_path / "poses.json"
    cal = tmp_path / "limits.json"
    assert asdict(load_workcell_poses(p, calibration_path=cal).below_grab) == asdict(BelowGrabConfig())
    assert not p.exists()
    legacy = dict(below_sign_x=1., sign_x=-1., below_half_width_px=380., grab_z_mm=43.,
                  target_u=1010., target_v=550., px_per_mm_u=7.29, below_wait_timeout_s=18., custom=5)
    p.write_text(json.dumps(dict(chassis_arm_servo=legacy, below_grab={"target_u": 980.},
                                 ring_slots={"3": dict(x=42., work_z=24., extra=9)}, other=[1])))
    before = p.read_bytes()
    poses = load_workcell_poses(p, calibration_path=cal)
    cfg = poses.below_grab
    assert p.read_bytes() == before
    assert (cfg.target_u, cfg.target_v, cfg.grab_z_mm, cfg.sign_x) == (980., 550., 43., 1.)
    assert (cfg.px_per_mm_u, cfg.half_width_px, cfg.wait_timeout_s) == (7.29, 380., 18.)
    assert not cfg.uv_saved and not cfg.grab_z_saved and not any(poses.ring_slots_saved.values())
    assert poses.ring_slots[3].stack_z is None
    cfg.uv_saved = cfg.grab_z_saved = poses.ring_slots_saved[3] = True
    save_workcell_poses(poses, p)
    doc = read_doc(p)
    assert doc["chassis_arm_servo"] == legacy and doc["other"] == [1]
    assert doc["ring_slots"]["3"]["extra"] == 9
    loaded = load_workcell_poses(p, calibration_path=cal)
    assert loaded.below_grab == cfg and loaded.ring_slots_saved == {1: False, 2: False, 3: True}


def make_poses(tmp_path):
    poses = WorkcellPoses(limits=calibration(tmp_path / "arm.json"),
                          turntable_view=AxisPose(**VIEWS["turntable_view"]))
    cfg = poses.below_grab
    cfg.uv_saved = cfg.grab_z_saved = True
    cfg.target_v = 660.
    cfg.wait_timeout_s = 1.55
    tt = poses.tray_turntable
    tt.load_pose.saved, tt.load_pose.work_z = True, 19.
    tt.captured_mask, tt.settle_s = 7, .02
    return poses


def make_runner(tmp_path, index, failure=None):
    batch = getattr(parse_task_code("156+123+516+231"), "batch" + str(index))
    rig = Rig(tmp_path, "RAW_PICK_" + str(index))
    poses = make_poses(tmp_path)
    moves, modes, progress, starts, feeds = [], [], [], [], []
    def mode(name, reset):
        modes.append(name)
        if name == "material":
            starts.append(rig.time)
        return True, ""
    def materials():
        elapsed = rig.time - starts[-1]
        cid = batch.colors[len(starts)-1]
        def item(u, v, t=rig.time, c=cid):
            return dict(color_id=c, center_x=u, center_y=v, captured=t, stable=True)
        # With the camera over the pick, the jaw hides the target. Continue
        # publishing other colours with a real, advancing exposure stamp.
        if any(abs(rig.arm_pose[k]-VIEWS["turntable_view"][k]) > .01 for k in "xr"):
            return [item(960., 490., c=3)]
        if failure == "repeat":
            return [item(960., 660., starts[-1]+.001)]
        if failure == "outside":
            return [item(960., 400.)]
        if failure == "moving":
            return [item(960.+elapsed*100., 660.)]
        if failure == "old":
            return [item(960., 660., rig.time-.60)]
        if failure == "limits":
            return [item(960., 850.)]
        if elapsed < .12:
            return [item(960., 660., starts[-1]), item(960., 660., rig.time+1.)]
        if elapsed < .46:
            return [item(960., 490.), item(960., 660., c=3)]
        if elapsed < .83:
            return [item(920.+elapsed*150., 660.)]
        return [item(960., 490.), item(960.+10*len(starts), 660.)]
    def send(op, axis, val, speed, accel):
        assert not any(rig.vel_out)
        if modes[-1] != "idle":
            assert modes[-1] == "material"
            assert ((op, axis) == (20, 2) or
                    (op == 2 and (axis in (1, 2) or val >= 13000)))
        if op == 28:
            assert rig.arm_pose["z"] >= poses.tray_turntable.load_pose.safe_z
        moves.append((op, axis, val))
        rig.advance(.005)
        if op == 2:
            rig.arm_pose["zxr"[axis]] = val / 100.
        return True, ""
    arm = ArmWorkcellExecutor(poses, send, rig.axis_feedback, lambda: ({}, {"captured_mask": 7}),
                              now_fn=lambda:rig.time, sleep_fn=rig.advance)
    original = arm.pick_below_uv_to_tray
    def record(u, v, tray, *, pre_descent_check, return_to_view):
        assert rig.time - starts[-1] >= .83 + poses.below_grab.still_dwell_s
        assert modes[-1] == "material" and callable(pre_descent_check)
        assert return_to_view == (tray < len(batch.colors)-1)
        feeds.append((u, v, tray))
        original(u, v, tray, pre_descent_check=pre_descent_check, return_to_view=return_to_view)
        if return_to_view:
            assert rig.arm_pose == VIEWS["turntable_view"]
        else:
            assert rig.arm_pose["z"] >= poses.tray_turntable.load_pose.safe_z
            assert rig.arm_pose["r"] == poses.tray_turntable.load_pose.r
    arm.pick_below_uv_to_tray = record
    runner = StationOpsRunner(set_vision_mode=mode, publish_twist=None, read_turntable=None,
        read_materials=materials, read_pickup=lambda:pytest.fail("legacy pickup"), read_rings=None,
        arm_executor=arm, report_progress=lambda *args:progress.append(args[0]),
        align_cfg=StationAlignConfig(), session_factory=lambda stage:rig.session,
        sleep_fn=rig.advance, now_fn=lambda:rig.time)
    return NS(**locals())


@pytest.mark.parametrize("index", [1, 2])
def test_raw_alignment_three_colors_real_executor(tmp_path, index):
    h = make_runner(tmp_path, index)
    h.runner.run_raw_pick(h.batch)
    assert h.feeds == [(970., 660., 0), (980., 660., 1), (990., 660., 2)]
    assert [v for op, axis, v in h.moves if op == 28] == [682, 2048, 3413]
    assert h.moves.count((2, 0, 5000)) == h.moves.count((2, 0, 1900)) == 3
    assert h.modes == ["material", "idle"] * 3 + ["idle"]
    assert h.progress == [1, 2, 3] and h.rig.arm_pose == VIEWS["travel"]


@pytest.mark.parametrize("why", ["repeat", "outside", "moving", "old", "limits"])
def test_raw_timeout_never_actuates(tmp_path, why):
    h = make_runner(tmp_path, 1, why)
    with pytest.raises(RuntimeError, match="红色.*超时.*最后状态"):
        h.runner.run_raw_pick(h.batch)
    assert not h.moves and not h.progress and h.modes[-1] == "idle"


def test_disabled_uses_only_calibrated_slots(tmp_path):
    h = make_runner(tmp_path, 1)
    h.poses.below_grab.enabled = False
    h.runner._read_pickup = lambda: dict(detected=True, ready=True, calibrated=True,
                                         captured=h.rig.time, slot_colors=h.batch.colors)
    h.runner._read_materials = lambda: ()
    h.arm.pick_turntable_slot_to_tray = lambda slot, n, **kw: h.feeds.append((slot, n))
    h.runner.run_raw_pick(h.batch)
    assert h.feeds == [("left", 0), ("right", 1), ("down", 2)]
    assert "material" not in h.modes


def test_fallback_circle_must_be_fresh(tmp_path):
    h = make_runner(tmp_path, 1)
    now = h.rig.time
    data = dict(detected=True, center_x_px=966., center_y_px=316., radius_px=385., captured=now)
    h.runner._read_turntable = lambda: data
    assert h.runner._locked_circle(None, 0.) == (966., 316., 385.)
    data["captured"] -= .61
    with pytest.raises(RuntimeError, match="圆心"):
        h.runner._locked_circle(None, 0.)


def test_idle_delay_invalidates_earlier_exposure(tmp_path):
    h = make_runner(tmp_path, 2)
    def delay(name, reset):
        if name == "idle":
            h.rig.advance(.81)
        return h.mode(name, reset)
    h.runner._set_vision_mode = delay
    with pytest.raises(RuntimeError, match="画面过期"):
        h.runner.run_raw_pick(h.batch)
    # The switch now follows XR. Neither work Z, closing nor tray is legal.
    assert any(op == 2 and axis in (1, 2) for op, axis, _ in h.moves)
    assert all((op, axis) == (20, 2) or (op == 2 and (axis != 0 or value >= 13000))
               for op, axis, value in h.moves)
    assert not h.progress and h.modes[-1] == "idle"


@pytest.mark.parametrize("stack,expected", [(None, 83.), (96., 96.), (150., None)])
def test_precheck_destination_before_tray(tmp_path, stack, expected):
    p = make_poses(tmp_path)
    p.ring_slots[2] = SlotPose(x=13., r=20., work_z=23., stack_z=stack, safe_z=115.)
    arm = ArmWorkcellExecutor(p, None, None, None)
    actions = []
    arm.tray_action = lambda n, act: actions.append(act)
    arm._place_at_coords = lambda x, r, h, z: actions.append(z())
    if expected is None:
        with pytest.raises(ValueError):
            arm.place_tray_to_ring(1, 2, stacked=True)
        assert not actions
    else:
        arm.place_tray_to_ring(1, 2, stacked=True)
        assert actions == ["test_pick", expected]


def test_invalid_xr_no_gripper_or_axis_cmd(tmp_path):
    arm = ArmWorkcellExecutor(make_poses(tmp_path), None, None, None)
    with pytest.raises(RuntimeError, match="转盘下方解算超限或无效: x_out_of_range"):
        arm.pick_below_uv_to_tray(960., 850., 0)
