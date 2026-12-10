from types import SimpleNamespace

import pytest

from r1_base.base_node import R1Base


class BaseWithoutHardware:
    _motion_allowed = R1Base._motion_allowed
    _motion_inhibit_reason = R1Base._motion_inhibit_reason
    _ops_pose_ready = R1Base._ops_pose_ready
    _pose_fresh = R1Base._pose_fresh
    _status_fresh = R1Base._status_fresh

    def __init__(self):
        self._serial = object()
        self._last_pose = object()
        self._last_status = SimpleNamespace(
            motor_ready=True,
            emergency_stop=False,
            safety_flags=0,
            ops_ready=True,
            ops_pose_valid=True,
        )
        self._last_pose_at = self._last_status_at = 10.0
        self.pose_timeout_s = self.status_timeout_s = 0.5
        self.require_ops_ready = True
        self.motion_enabled = True
        self.safety_stop_mask = 1


def test_fresh_ops_allows_motion_only_when_enabled():
    base = BaseWithoutHardware()
    assert base._ops_pose_ready(10.0)
    assert base._motion_allowed(10.0)
    base.motion_enabled = False
    assert not base._motion_allowed(10.0)


@pytest.mark.parametrize(
    ("field", "value", "reason"),
    [
        ("_serial", None, "串口"),
        ("_last_status_at", 9.0, "状态"),
        ("_last_pose_at", 9.0, "OPS"),
        ("ops_ready", False, "OPS"),
        ("ops_pose_valid", False, "OPS"),
        ("motor_ready", False, "电机"),
        ("emergency_stop", True, "急停"),
        ("safety_flags", 1, "安全"),
    ],
)
def test_missing_conditions_inhibit_motion(field, value, reason):
    base = BaseWithoutHardware()
    target = base._last_status if hasattr(base._last_status, field) else base
    setattr(target, field, value)
    assert reason in base._motion_inhibit_reason(10.0)
    assert not base._motion_allowed(10.0)
