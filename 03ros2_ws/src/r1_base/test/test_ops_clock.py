"""Host transport jitter must not change the velocity of a fixed-rate OPS trace."""
from types import SimpleNamespace

import pytest

from r1_base.conversions import ops_velocity_dt


@pytest.mark.parametrize("receipt,previous,current,expected", [
    (.010, 15, 16, .020),
    (.005, 15, 16, .020),
    (.010, 15, 17, .040),
    (.040, 15, 16, .020),
    (.036, 0xFFFFFFFF, 1, .040),
    (.014, None, 13, .020),
    (.014, 12, None, .020),
    (.014, 12, 12, 0.),
    (.014, 12, 0, 0.),
    (.014, 12, 22, .200),
    (.014, -1, 0, 0.),
    (.014, 0xFFFFFFFF, 0x100000000, 0.),
    (.095, 23, 24, .020),
    (.125, 23, 29, .120),
    (.600, 23, 24, .020),  # node discards the derivative after a long gap
    (.0136, 100, 103, .060),
    (.0001, 23, 26, .060),
    (0., 23, 24, 0.),
    (-.010, 23, 24, 0.),
])
def test_ops_pair(receipt, previous, current, expected):
    assert ops_velocity_dt(receipt, previous, current) == pytest.approx(expected)


def test_ros_twist_jitter_gap_and_status_fallback():
    pytest.importorskip("rclpy")
    from r1_base.base_node import R1Base

    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 123))
    base = SimpleNamespace(
        _previous_pose=None, _previous_pose_sequence=None,
        ops_x_sign=1., ops_y_sign=1., ops_yaw_sign=1., ops_yaw_offset_deg=0.,
        odom_x_offset_m=0., odom_y_offset_m=0., maximum_pose_dt_s=.5,
        twist_filter_alpha=1., get_clock=lambda: clock,
    )

    def feed(mm, now, seq=None):
        R1Base._apply_ops_pose(base, 0., mm, 0., now, sequence=seq)
        assert base._last_pose_at == now
        assert base._odom_sample[2] == 123
        return base._twist.vx

    assert feed(0., 1., 10) == 0.
    assert feed(10., 1.040, 11) == pytest.approx(.5)
    assert feed(30., 1.050, 13) == pytest.approx(.5)
    assert feed(40., 1.055, 14) == pytest.approx(.5)
    assert feed(50., 1.080) == pytest.approx(.4)
    assert feed(60., 1.105, 15) == pytest.approx(.4)
    assert feed(500., 1.705, 16) == 0.
    assert feed(528., 1.7186, 19) == pytest.approx(.028/.060)
    assert base._last_ops_burst == (16, 19, 13.6, 60.)
    assert feed(538., 1.719, 20) == pytest.approx(.5)
    prior = base._odom_sample
    for now, seq in [(1.720, 20), (1.721, 18), (1.722, 1000), (1.725, -1), (2.30, 20)]:
        R1Base._apply_ops_pose(base, 0., 999., 0., now, sequence=seq)
        assert base._last_pose_at == base._last_ops_text_at == 1.719
        assert base._odom_sample is prior
    assert feed(0., 2.31, 1) == 0.
    assert feed(10., 2.32, 2) == pytest.approx(.5)
    assert feed(20., 2.321) == pytest.approx(.5)
