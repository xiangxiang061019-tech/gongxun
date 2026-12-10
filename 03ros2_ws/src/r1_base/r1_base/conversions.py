"""Frame and velocity conversions used by the base node and tests."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Twist2D:
    vx: float
    vy: float
    wz: float


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def ops_pose_to_odom(
    x_mm: int,
    y_mm: int,
    yaw_mdeg: int,
    *,
    x_sign: float,
    y_sign: float,
    yaw_sign: float,
    yaw_offset_deg: float,
    x_offset_m: float,
    y_offset_m: float,
    swap_xy: bool = False,
) -> Pose2D:
    """Convert OPS coordinates to the ROS odom/base pose.

    By default the position axes are already aligned with the supplied yaw.
    ``swap_xy`` selects a legacy +Y/-X position mapping.
    """
    if swap_xy:
        ros_x = y_sign * y_mm / 1000.0
        ros_y = -x_sign * x_mm / 1000.0
    else:
        ros_x = x_sign * x_mm / 1000.0
        ros_y = y_sign * y_mm / 1000.0
    return Pose2D(
        x=x_offset_m + ros_x,
        y=y_offset_m + ros_y,
        yaw=wrap_angle(
            yaw_sign * math.radians(yaw_mdeg / 1000.0)
            + math.radians(yaw_offset_deg)
        ),
    )


def odom_delta_to_body_velocity(
    previous: Pose2D, current: Pose2D, dt: float
) -> Twist2D:
    """Differentiate two world poses into a base_link twist."""
    if dt <= 0.0:
        return Twist2D(0.0, 0.0, 0.0)
    yaw_delta = wrap_angle(current.yaw - previous.yaw)
    world_vx = (current.x - previous.x) / dt
    world_vy = (current.y - previous.y) / dt
    mid_yaw = previous.yaw + yaw_delta * 0.5
    c = math.cos(mid_yaw)
    s = math.sin(mid_yaw)
    return Twist2D(
        vx=c * world_vx + s * world_vy,
        vy=-s * world_vx + c * world_vy,
        wz=yaw_delta / dt,
    )


def clamp(value: float, limit: float) -> float:
    return max(-abs(limit), min(abs(limit), value))
