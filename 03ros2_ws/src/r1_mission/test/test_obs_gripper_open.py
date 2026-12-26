"""Tests for Layer 87: open gripper on all observation views except qr_view."""
import json
import struct
import threading
from types import SimpleNamespace as NS

import pytest

from r1_mission import mission_node as mn
from r1_mission.arm_executor import ArmWorkcellExecutor, AxisPose, PlaceView, WorkcellPoses, load_workcell_poses
from r1_mission.station_runtime import alignment_views
from r1_mission.workcell_config import calibration
from test_align_only import active_r1, r1_tour, tour  # noqa: F401


def _make_exec(tmp_path, *, grip_pos=1051, mask=7, open_raw=2401, grip_speed=2000):
    cal_file = tmp_path / "arm_calibration.json"
    cal_file.write_text(json.dumps({
        "arm_limits": {
            "0": {"max_limit": 150.0},
            "1": {"max_limit": 88.0},
            "2": {"max_limit": 330.0, "rotate_min_z_mm": 100.0},
        },
        "gripper": {"closed_raw": 1051, "center_raw": 1749, "open_raw": open_raw, "speed": grip_speed},
    }), encoding="utf-8")
    poses = WorkcellPoses(
        limits=calibration(cal_file),
        travel=AxisPose(140.0, 0.0, 0.0),
        qr_view=AxisPose(140.0, 0.0, 90.0),
        turntable_view=AxisPose(100.0, 20.0, 90.0),
        place_view=PlaceView(150.0, 0.0, 90.0, stack_z=120.0),
        grip_speed=grip_speed,
        fallback_open_pos=open_raw,
        auto_safe_z=140.0,
    )
    clock = [10.0]
    axes = {
        "0": dict(pos=140.0, target=140.0, moving=False, state_name="READY", homed=True, motor_ok=True, fault=0),
        "1": dict(pos=0.0, target=0.0, moving=False, state_name="READY", homed=True, motor_ok=True, fault=0),
        "2": dict(pos=0.0, target=0.0, moving=False, state_name="READY", homed=True, motor_ok=True, fault=0),
    }
    grip = dict(pos=grip_pos, moving=False, online=True)
    cal = dict(captured_mask=mask, open_raw=open_raw if (mask & 4) else None)
    calls = []

    def send(op, axis, target, speed, accel):
        calls.append((op, axis, target, speed))
        if op == 2:
            axes[str(axis)].update(pos=target / 100.0, target=target / 100.0)
        elif op == 20 and axis == 2:
            grip["pos"] = open_raw
        elif op == 9 and axis == 0:
            grip["pos"] = target
        clock[0] += 0.02
        return True, "ok"

    def read_arm():
        return {k: dict(v, rx_mono=clock[0]) for k, v in axes.items()}

    def read_grip():
        return dict(grip, rx_mono=clock[0]), dict(cal, rx_mono=clock[0])

    def sleep(dt):
        clock[0] += dt

    ex = ArmWorkcellExecutor(poses, send, read_arm, read_grip, sleep_fn=sleep, now_fn=lambda: clock[0])
    return ex, calls, grip, cal_file


@pytest.mark.parametrize("method,kwargs", [
    ("move_to_turntable_view", {}),
    ("move_to_place_view", {"stacked": False}),
    ("move_to_place_view", {"stacked": True}),
])
def test_non_qr_observation_views_open_closed_gripper_after_pose(tmp_path, method, kwargs):
    ex, calls, grip, _ = _make_exec(tmp_path, grip_pos=1051, mask=7, open_raw=2401, grip_speed=2000)
    getattr(ex, method)(**kwargs)
    assert grip["pos"] == 2401
    assert calls[-1] == (20, 2, 0, 2000)
    assert any(op == 2 for op, _, _, _ in calls[:-1])


@pytest.mark.parametrize("method", ["move_to_qr_view", "move_to_travel"])
def test_qr_view_and_travel_never_touch_gripper(tmp_path, method):
    ex, calls, grip, _ = _make_exec(tmp_path, grip_pos=1051, mask=7, open_raw=2401)
    getattr(ex, method)()
    assert grip["pos"] == 1051
    assert not any(op in (9, 20) for op, _, _, _ in calls)


def test_already_open_gripper_skips_redundant_command(tmp_path):
    ex, calls, grip, _ = _make_exec(tmp_path, grip_pos=2390, mask=7, open_raw=2401)
    ex.move_to_turntable_view()
    assert not any(op in (9, 20) for op, _, _, _ in calls)
    assert grip["pos"] == 2390


def test_unmasked_cal_uses_fallback_open_pos_not_zero(tmp_path):
    ex, calls, grip, _ = _make_exec(tmp_path, grip_pos=0, mask=0, open_raw=2401, grip_speed=2000)
    ex.move_to_place_view()
    assert calls[-1] == (9, 0, 2401, 2000)
    assert grip["pos"] == 2401


def test_loaders_pick_up_calibrated_open_raw_and_speed(tmp_path, monkeypatch):
    monkeypatch.setenv("R1_CONFIG_HOME", str(tmp_path))
    cal_dir = tmp_path / "r1_ui"
    cal_dir.mkdir(parents=True)
    cal_file = cal_dir / "arm_calibration.json"
    cal_file.write_text(json.dumps({
        "arm_limits": {"0": {"max_limit": 150.0}, "1": {"max_limit": 88.0}, "2": {"max_limit": 330.0, "rotate_min_z_mm": 100.0}},
        "gripper": {"closed_raw": 1051, "center_raw": 1749, "open_raw": 2401, "speed": 2000},
    }), encoding="utf-8")
    poses_file = tmp_path / "r1_arm" / "workcell_poses.json"
    poses_file.parent.mkdir(parents=True)
    poses_file.write_text(json.dumps({
        "travel": {"z": 140.0, "x": 0.0, "r": 0.0},
        "turntable_view": {"z": 100.0, "x": 20.0, "r": 90.0},
        "place_view": {"z": 150.0, "x": 0.0, "r": 90.0},
    }), encoding="utf-8")

    p_full = load_workcell_poses(poses_file, calibration_path=cal_file)
    assert p_full.grip_speed == 2000 and p_full.fallback_open_pos == 2401 and p_full.fallback_close_pos == 1051

    import r1_mission.workcell_config as wc
    from functools import partial
    monkeypatch.setattr(wc, "calibration", partial(wc.calibration, path=cal_file))
    p_align = alignment_views(poses_file, {})
    assert p_align.grip_speed == 2000 and p_align.fallback_open_pos == 2401


def test_align_only_wire_guard_allows_open_and_blocks_close(active_r1):
    n = active_r1.n
    n._workcell_poses.fallback_open_pos = 2401
    assert n._send_arm_cmd(20, 2, 0)[0]
    assert n._send_arm_cmd(9, 0, 2401)[0]
    for bad in ((20, 0, 0), (20, 1, 0), (9, 0, 1051), (9, 0, 1900), (28, 2, 100)):
        with pytest.raises(mn.DriveError, match="纯纠偏"):
            n._send_arm_cmd(*bad)


def test_gripper_cal_status_decodes_open_raw_only_when_masked():
    n = object.__new__(mn.MissionNode)
    n._station_lock = threading.Lock()
    n._lower_gripper_cal = {}
    pkt_masked = struct.pack("<BBBBHHHHHBB", 0x02, 0x07, 0, 0, 1500, 1051, 1749, 2401, 10, 1, 0)
    n._on_lower_gripper_cal_status(NS(data=pkt_masked.hex()))
    assert n._lower_gripper_cal["open_raw"] == 2401
    assert n._lower_gripper_cal["closed_raw"] == 1051

    pkt_unmasked = struct.pack("<BBBBHHHHHBB", 0x00, 0x00, 0, 0, 0, 0, 0, 0, 10, 1, 0)
    n._on_lower_gripper_cal_status(NS(data=pkt_unmasked.hex()))
    assert n._lower_gripper_cal["open_raw"] is None
