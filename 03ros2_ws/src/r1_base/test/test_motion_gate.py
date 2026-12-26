from types import SimpleNamespace

import pytest

from r1_base.base_node import R1Base


class BaseWithoutHardware:
    _motion_allowed = R1Base._motion_allowed
    _motion_inhibit_reason = R1Base._motion_inhibit_reason
    _hardware_stop_reported = R1Base._hardware_stop_reported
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


def test_odometry_keeps_measurement_stamp_while_tf_timer_advances():
    from r1_base.conversions import Pose2D, Twist2D
    from builtin_interfaces.msg import Time

    class Clock:
        n = 0
        def now(self):
            self.n += 1
            return SimpleNamespace(to_msg=lambda: Time(sec=self.n, nanosec=0))

    clock = Clock()
    header = clock.now().to_msg()
    odom, transforms = [], []
    base = SimpleNamespace(
        get_clock=lambda: clock, _pose_fresh=lambda now: True,
        _odom_sample=(Pose2D(.1,.2,.3),Twist2D(.01,.02,.03),header),
        odom_frame='odom', base_frame='base_link',
        pose_xy_variance=.001, pose_yaw_variance=.001, twist_variance=.001,
        _odom_pub=SimpleNamespace(publish=odom.append),
        _tf_broadcaster=SimpleNamespace(sendTransform=transforms.append))
    for _ in range(2):
        R1Base._publish_odometry(base)
    assert [msg.header.stamp.sec for msg in odom] == [1,1]
    assert [msg.header.stamp.sec for msg in transforms] == [2,3]


@pytest.mark.parametrize('reason', ['cancel', 'disabled', 'timeout', 'ops'])
def test_segment_owner_blocks_velocity_and_stops_without_resume(reason):
    import threading
    import time
    from r1_interfaces.msg import SegmentCommand
    from r1_base.serial_tx import SerialTx
    from r1_base.segment_link import SegmentSession
    from r1_base.rk_protocol import SEG_START, build_frame

    b = object.__new__(R1Base)
    b._write_lock = threading.Lock()
    b._serial = object()
    b._nav_busy = b.motion_enabled = True
    b._tx = SerialTx()
    b._tx.put_request(build_frame(SEG_START, 0, bytes(4)))
    b._command = (None, 1.)
    reports = []
    b._segment_pub = SimpleNamespace(publish=reports.append)
    b._motion_inhibit_reason = lambda now: 'OPS invalid' if reason == 'ops' else ''
    now = time.monotonic()
    b._segment_session = SegmentSession(SimpleNamespace(token=2, parts=[1]), now)
    b._on_cmd_vel(object())
    assert b._command == (None, 1.)
    b._on_segments(SegmentCommand(token=3, action=SegmentCommand.CANCEL))
    assert b._nav_busy
    if reason == 'cancel':
        b._on_segments(SegmentCommand(token=2, action=SegmentCommand.CANCEL))
    else:
        b.motion_enabled = reason != 'disabled'
        b._stream_motion(now + (.19 if reason == 'timeout' else .01))
    assert not b._nav_busy and b._segment_session is None
    assert not b._tx.requests and b._tx.stop and b._command[1] == float('-inf')
    assert len(reports) == 1 and reports[0].token == 2
