"""Tests for Layer 58 Web UI _execute_pose opening gripper on non-QR observation views."""
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission import workcell_config as wc
from test_servo_tray import rig  # noqa: F401


def _seed_views(rig):
    wc.update_file(rig.c, {
        "arm_limits": {
            "0": {"max_limit": 150.0},
            "1": {"max_limit": 88.0},
            "2": {"max_limit": 330.0, "rotate_min_z_mm": 50.0},
        },
        "gripper": {"closed_raw": 1051, "center_raw": 1749, "open_raw": 2401, "speed": 2000},
    })
    wc.update_file(rig.p, {
        "travel": {"z": 100.0, "x": 0.0, "r": 0.0},
        "qr_view": {"z": 100.0, "x": 0.0, "r": 90.0},
        "turntable_view": {"z": 100.0, "x": 20.0, "r": 90.0},
        "place_view": {"z": 120.0, "x": 0.0, "r": 90.0, "stack_z": 110.0},
    })
    rig.axes["0"].update(pos=100.0, target=100.0, max_limit=150.0)
    rig.axes["1"].update(pos=0.0, target=0.0)
    rig.axes["2"].update(pos=0.0, target=0.0)
    rig.n.lower_status["gripper"] = {"pos": 1051, "moving": False, "online": True, "rx_mono": time.monotonic()}
    rig.n.lower_status["gripper_cal"] = {"active": False, "captured_mask": 7, "open_raw": 2401, "rx_mono": time.monotonic()}
    orig_svc = rig.n._call_service
    def svc(client, req, **kw):
        res = orig_svc(client, req, **kw)
        if req.op == 20 and req.axis == 2:
            rig.n.lower_status["gripper"].update(pos=2401, moving=False, rx_mono=time.monotonic())
        return res
    rig.n._call_service = svc
    rig.n._pose_start_blocker = lambda **kw: False
    rig.n._pose_motion_blocker = lambda: False
    rig.n._gate_feedback = lambda now: None
    rig.refresh()


@pytest.mark.parametrize("action,name,stacked", [
    ("go", "turntable_view", False),
    ("go", "place_view", False),
    ("go", "place_view", True),
    ("legacy_view", "turntable_view", False),
])
def test_ui_execute_pose_opens_gripper_on_non_qr_views(rig, action, name, stacked):
    _seed_views(rig)
    rig.n._execute_pose(action, name, stacked)
    assert (20, 2, 0) in rig.calls
    assert rig.n.lower_status["gripper"]["pos"] == 2401


@pytest.mark.parametrize("name", ["qr_view", "travel"])
def test_ui_execute_pose_keeps_gripper_untouched_on_qr_and_travel(rig, name):
    _seed_views(rig)
    rig.n._execute_pose("go", name, False)
    assert not any(op in (9, 20) for op, _, _ in rig.calls)
    assert rig.n.lower_status["gripper"]["pos"] == 1051


def test_ui_execute_pose_blocks_obs_view_when_gripper_cal_active(rig):
    _seed_views(rig)
    rig.n.lower_status["gripper_cal"]["active"] = True
    with pytest.raises(RuntimeError, match="夹爪标定"):
        rig.n._execute_pose("go", "turntable_view", False)
    assert not rig.calls
