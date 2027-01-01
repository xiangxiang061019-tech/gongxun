"""Calibrated body frame for bounded, stationary workcell operations."""

import math
from typing import NamedTuple


class MotionError(RuntimeError):
    pass


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def in_body(dx, dy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def body_target(pose, forward_mm=0.0, left_mm=0.0, yaw_deg=0.0):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return Pose(
        pose.x + (c * forward_mm - s * left_mm) * 0.001,
        pose.y + (s * forward_mm + c * left_mm) * 0.001,
        wrap(pose.yaw + math.radians(yaw_deg)),
    )


def displacement(start, end):
    x, y = in_body(end.x - start.x, end.y - start.y, start.yaw)
    return x * 1000.0, y * 1000.0, math.degrees(wrap(end.yaw - start.yaw))


def safe_target(field, origin, target, *, exact=True):
    a = (origin.x * 1000, origin.y * 1000)
    b = (target.x * 1000, target.y * 1000)
    if abs(wrap(target.yaw - origin.yaw)) > 1e-6 or not field.visible(a, b, origin.yaw, margin=4.0):
        raise MotionError("工位补行程扫掠碰撞或裕量不足")
