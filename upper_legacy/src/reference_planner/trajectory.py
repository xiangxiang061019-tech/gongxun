from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, pi, sin, sqrt, tan
from typing import Callable, Sequence

from .trajectory_transfer import TrajectorySample


@dataclass(frozen=True)
class TebLiteConfig:
    """固定短时域参数，避免在 Tk 主线程执行不可控的优化。"""

    node_count: int = 8
    horizon_ms: int = 1000
    gradient_iterations: int = 3
    max_speed_mm_s: float = 1500.0
    smooth_corners: bool = False
    corner_radius_mm: float = 200.0
    corner_samples: int = 8
    hold_heading: bool = False


def smooth_corner_path(
    path_mm: Sequence[tuple[float, float]],
    *,
    radius_mm: float = 200.0,
    samples_per_corner: int = 8,
) -> list[tuple[float, float]]:
    """Replace polyline vertices with tangent circular arcs for an omni base."""
    if len(path_mm) < 2:
        raise ValueError("path must contain at least two points")
    if radius_mm <= 0.0 or samples_per_corner < 2:
        raise ValueError("invalid corner smoothing configuration")

    result: list[tuple[float, float]] = [tuple(map(float, path_mm[0]))]
    for index in range(1, len(path_mm) - 1):
        previous = tuple(map(float, path_mm[index - 1]))
        vertex = tuple(map(float, path_mm[index]))
        following = tuple(map(float, path_mm[index + 1]))
        in_length = hypot(vertex[0] - previous[0], vertex[1] - previous[1])
        out_length = hypot(following[0] - vertex[0], following[1] - vertex[1])
        if in_length <= 1e-6 or out_length <= 1e-6:
            result.append(vertex)
            continue
        in_unit = ((vertex[0] - previous[0]) / in_length,
                   (vertex[1] - previous[1]) / in_length)
        out_unit = ((following[0] - vertex[0]) / out_length,
                    (following[1] - vertex[1]) / out_length)
        turn_cross = in_unit[0] * out_unit[1] - in_unit[1] * out_unit[0]
        turn_dot = max(-1.0, min(1.0, in_unit[0] * out_unit[0] +
                                  in_unit[1] * out_unit[1]))
        if abs(turn_cross) <= 1e-6 or turn_dot <= -0.999:
            result.append(vertex)
            continue
        angle = abs(atan2(turn_cross, turn_dot))
        tangent = radius_mm * tan(angle / 2.0)
        tangent = min(tangent, in_length * 0.45, out_length * 0.45)
        if tangent <= 1e-6:
            result.append(vertex)
            continue
        radius = tangent * tan((pi - angle) / 2.0)
        entry = (vertex[0] - in_unit[0] * tangent,
                 vertex[1] - in_unit[1] * tangent)
        exit_point = (vertex[0] + out_unit[0] * tangent,
                      vertex[1] + out_unit[1] * tangent)
        side = 1.0 if turn_cross > 0.0 else -1.0
        normal_in = (-in_unit[1] * side, in_unit[0] * side)
        center = (entry[0] + normal_in[0] * radius,
                  entry[1] + normal_in[1] * radius)
        start_angle = atan2(entry[1] - center[1], entry[0] - center[0])
        delta = side * angle
        result.append(entry)
        for sample_index in range(1, samples_per_corner):
            sample_angle = start_angle + delta * sample_index / samples_per_corner
            result.append((center[0] + radius * cos(sample_angle),
                           center[1] + radius * sin(sample_angle)))
        result.append(exit_point)
    result.append(tuple(map(float, path_mm[-1])))
    return result


def _polyline_point(path: Sequence[tuple[float, float]], distance: float) -> tuple[float, float]:
    remaining = max(0.0, distance)
    for start, end in zip(path, path[1:]):
        length = hypot(end[0] - start[0], end[1] - start[1])
        if length <= 1e-6:
            continue
        if remaining <= length:
            ratio = remaining / length
            return (start[0] + ratio * (end[0] - start[0]),
                    start[1] + ratio * (end[1] - start[1]))
        remaining -= length
    return path[-1]


def _unwrap_heading_deg(value: float, reference: float) -> float:
    while value - reference > 180.0:
        value -= 360.0
    while value - reference <= -180.0:
        value += 360.0
    return value


def generate_teb_lite_trajectory(
    path_mm: Sequence[tuple[float, float]],
    *,
    start_yaw_deg: float = 0.0,
    goal_yaw_deg: float | None = None,
    config: TebLiteConfig = TebLiteConfig(),
    is_state_valid: Callable[[tuple[float, float]], bool] | None = None,
) -> list[TrajectorySample]:
    """Generate a short, time-parameterized omni-base trajectory.

    This is a deterministic TEB-lite front end: nodes are distributed over a
    fixed horizon, three smoothing passes minimize corner velocity jumps, and
    invalid candidates are rejected by the existing static map predicate.
    """
    if len(path_mm) < 2:
        raise ValueError("path must contain at least two points")
    if config.node_count < 2 or config.horizon_ms <= 0:
        raise ValueError("invalid TEB-lite configuration")
    if is_state_valid is None:
        is_state_valid = lambda _point: True

    if config.smooth_corners:
        path_mm = smooth_corner_path(
            path_mm,
            radius_mm=config.corner_radius_mm,
            samples_per_corner=config.corner_samples,
        )

    lengths = [hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path_mm, path_mm[1:])]
    total_length = sum(lengths)
    if total_length <= 1e-6:
        raise ValueError("path length must be positive")
    nodes = [
        _polyline_point(path_mm, total_length * index / (config.node_count - 1))
        for index in range(config.node_count)
    ]
    for _ in range(config.gradient_iterations):
        for index in range(1, len(nodes) - 1):
            candidate = (
                0.25 * nodes[index - 1][0] + 0.5 * nodes[index][0] + 0.25 * nodes[index + 1][0],
                0.25 * nodes[index - 1][1] + 0.5 * nodes[index][1] + 0.25 * nodes[index + 1][1],
            )
            if is_state_valid(candidate):
                nodes[index] = candidate

    samples: list[TrajectorySample] = []
    headings: list[float] = []
    for index in range(len(nodes)):
        previous = nodes[max(0, index - 1)]
        following = nodes[min(len(nodes) - 1, index + 1)]
        tangent_heading = degrees(atan2(
            following[1] - previous[1], following[0] - previous[0],
        ))
        if index == 0:
            tangent_heading = start_yaw_deg
        elif not headings:
            tangent_heading = _unwrap_heading_deg(tangent_heading, start_yaw_deg)
        else:
            tangent_heading = _unwrap_heading_deg(tangent_heading, headings[-1])
        headings.append(tangent_heading)
    if goal_yaw_deg is not None and not config.hold_heading:
        headings[-1] = _unwrap_heading_deg(goal_yaw_deg, headings[-2])

    for index, point in enumerate(nodes):
        previous = nodes[max(0, index - 1)]
        following = nodes[min(len(nodes) - 1, index + 1)]
        dt_s = config.horizon_ms / 1000.0 / (config.node_count - 1)
        vx = (following[0] - previous[0]) / (2.0 * dt_s)
        vy = (following[1] - previous[1]) / (2.0 * dt_s)
        if index == 0:
            vx = (nodes[1][0] - nodes[0][0]) / dt_s
            vy = (nodes[1][1] - nodes[0][1]) / dt_s
        elif index == len(nodes) - 1:
            vx = (nodes[-1][0] - nodes[-2][0]) / dt_s
            vy = (nodes[-1][1] - nodes[-2][1]) / dt_s
        speed = hypot(vx, vy)
        if speed > config.max_speed_mm_s:
            scale = config.max_speed_mm_s / speed
            vx *= scale
            vy *= scale
        yaw = start_yaw_deg if config.hold_heading else headings[index]
        if index == 0:
            vw_mrad_s = 0.0
        else:
            vw_mrad_s = (headings[index] - headings[index - 1]) / dt_s * pi / 180.0 * 1000.0
        if index == len(nodes) - 1:
            vx = 0.0
            vy = 0.0
        samples.append(TrajectorySample(
            t_ms=round(config.horizon_ms * index / (config.node_count - 1)),
            x_mm=nodes[index][0], y_mm=nodes[index][1], yaw_deg=yaw,
            vx_mm_s=vx, vy_mm_s=vy, vw_mrad_s=vw_mrad_s,
        ))
    return samples


def generate_teb_trajectory(
    plan_map_or_path,
    pose: tuple[float, float, float] | tuple[float, float] | None = None,
    goal: tuple[float, float, float] | tuple[float, float] | None = None,
    obstacles=(),
    config: TebLiteConfig = TebLiteConfig(),
) -> list[TrajectorySample]:
    """Compatibility entry point for map/pose/goal callers.

    The current planner already supplies a collision-checked polyline.  When
    given a map and endpoints, this wrapper uses that map's placement check;
    callers with a preplanned polyline can pass it directly.
    """
    del obstacles
    if pose is None and goal is None:
        path = plan_map_or_path
        start_yaw = 0.0
        goal_yaw = None
        valid = None
    else:
        if pose is None or goal is None:
            raise ValueError("pose and goal must be provided together")
        start_point = (float(pose[0]), float(pose[1]))
        goal_point = (float(goal[0]), float(goal[1]))
        path = [start_point, goal_point]
        start_yaw = float(pose[2]) if len(pose) > 2 else 0.0
        goal_yaw = float(goal[2]) if len(goal) > 2 else None
        valid = getattr(plan_map_or_path, "can_place_robot", None)
    return generate_teb_lite_trajectory(
        path, start_yaw_deg=start_yaw, goal_yaw_deg=goal_yaw,
        config=config, is_state_valid=valid,
    )
