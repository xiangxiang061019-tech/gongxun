import math

from r1_base.conversions import (
    Pose2D,
    clamp,
    odom_delta_to_body_velocity,
    ops_pose_to_odom,
)


def test_ops_pose_uses_ninety_degree_ros_offset():
    pose = ops_pose_to_odom(
        1000,
        2000,
        10000,
        x_sign=1.0,
        y_sign=1.0,
        yaw_sign=1.0,
        yaw_offset_deg=90.0,
        x_offset_m=0.0,
        y_offset_m=0.0,
    )
    assert pose.x == 1.0
    assert pose.y == 2.0
    assert math.isclose(pose.yaw, math.radians(100.0))


def test_forward_motion_in_north_facing_frame_is_body_vx():
    previous = Pose2D(0.0, 0.0, math.pi / 2.0)
    current = Pose2D(0.0, 0.2, math.pi / 2.0)
    twist = odom_delta_to_body_velocity(previous, current, 1.0)
    assert math.isclose(twist.vx, 0.2)
    assert math.isclose(twist.vy, 0.0, abs_tol=1e-12)
    assert math.isclose(twist.wz, 0.0)


def test_clamp_limits_both_signs():
    assert clamp(2.0, 0.5) == 0.5
    assert clamp(-2.0, 0.5) == -0.5
