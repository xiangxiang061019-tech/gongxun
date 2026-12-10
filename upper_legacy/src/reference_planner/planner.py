from __future__ import annotations

from dataclasses import dataclass
from math import ceil, hypot

from .astar import astar
from .grid import build_blocked_grid, grid_to_world, world_to_grid
from .model import PlannerMap
from .planner_config import (
    PLANNER_SAFETY_SAMPLE_MM as SAFETY_SAMPLE_MM,
    PLANNER_SHORT_JUNCTION_MM as SHORT_JUNCTION_MM,
)


@dataclass(frozen=True)
class PlanningResult:
    success: bool
    path_mm: list[tuple[float, float]]
    length_mm: float
    reason: str


def plan_route(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> PlanningResult:
    if not plan_map.within_bounds(start_mm) or not plan_map.within_bounds(goal_mm):
        return PlanningResult(False, [], 0.0, "起点或终点超出地图范围")
    if not plan_map.can_place_robot(start_mm):
        return PlanningResult(False, [], 0.0, "起点位置无法完整容纳底盘")
    if not plan_map.can_place_robot(goal_mm):
        return PlanningResult(False, [], 0.0, "终点位置无法完整容纳底盘")

    blocked = build_blocked_grid(plan_map)
    start = world_to_grid(plan_map, start_mm)
    goal = world_to_grid(plan_map, goal_mm)
    grid_path = astar(plan_map, start, goal, blocked)
    if not grid_path:
        return PlanningResult(False, [], 0.0, "没有可行路线")

    path_mm = _simplify_path([grid_to_world(plan_map, point) for point in grid_path])
    if len(path_mm) == 1:
        path_mm = [start_mm] if start_mm == goal_mm else [start_mm, goal_mm]
    else:
        path_mm = _align_path_endpoints(path_mm, start_mm, goal_mm)
        path_mm = _remove_short_safe_junctions(plan_map, path_mm)
    length_mm = sum(
        hypot(point[0] - previous[0], point[1] - previous[1])
        for previous, point in zip(path_mm, path_mm[1:])
    )
    reason = "绕行" if len(path_mm) > 2 or plan_map.closures else "直达"
    return PlanningResult(True, path_mm, length_mm, reason)


def _segment_is_safe(
    plan_map: PlannerMap,
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> bool:
    """Check a continuous shortcut, not just its two endpoint cells."""
    distance = hypot(goal_mm[0] - start_mm[0], goal_mm[1] - start_mm[1])
    sample_count = max(1, ceil(distance / SAFETY_SAMPLE_MM))
    return all(
        plan_map.can_place_robot((
            start_mm[0] + (goal_mm[0] - start_mm[0]) * index / sample_count,
            start_mm[1] + (goal_mm[1] - start_mm[1]) * index / sample_count,
        ))
        for index in range(sample_count + 1)
    )


def _remove_short_safe_junctions(
    plan_map: PlannerMap,
    path_mm: list[tuple[float, float]],
) -> list[tuple[float, float]]:
    """Remove tiny grid corrections when a continuous shortcut is safe.

    Grid planning can leave a 25 mm correction on both sides of a corner.
    Those corrections do not improve clearance but become an unnecessary
    heading change on the real chassis.  Only a junction adjacent to a short
    segment is removed, so long corridor corners remain cardinal and stable.
    """
    result = list(path_mm)
    changed = True
    while changed and len(result) > 2:
        changed = False
        for index in range(1, len(result) - 1):
            previous = result[index - 1]
            current = result[index]
            following = result[index + 1]
            before = hypot(current[0] - previous[0], current[1] - previous[1])
            after = hypot(following[0] - current[0], following[1] - current[1])
            # Collapse a tiny two-sided grid jog only when both pieces are
            # short. Removing a long-corridor corner merely because its last
            # correction is short would create a large diagonal shortcut and
            # reintroduce an expensive heading change.
            if before > SHORT_JUNCTION_MM or after > SHORT_JUNCTION_MM:
                continue
            if not _segment_is_safe(plan_map, previous, following):
                continue
            del result[index]
            changed = True
            break
    return result


def _align_path_endpoints(
    path: list[tuple[float, float]],
    start_mm: tuple[float, float],
    goal_mm: tuple[float, float],
) -> list[tuple[float, float]]:
    """Attach exact endpoints while preserving cardinal grid segments.

    Replacing a grid-cell centre directly with a non-centre waypoint creates
    a short diagonal at the beginning or end of an otherwise orthogonal path.
    Move the adjacent point onto the endpoint coordinate on its existing
    cardinal axis instead.
    """
    aligned = list(path)
    first_dx = path[1][0] - path[0][0] if len(path) > 1 else 0.0
    first_dy = path[1][1] - path[0][1] if len(path) > 1 else 0.0
    last_dx = path[-1][0] - path[-2][0] if len(path) > 1 else 0.0
    last_dy = path[-1][1] - path[-2][1] if len(path) > 1 else 0.0
    aligned[0] = start_mm
    aligned[-1] = goal_mm

    if len(aligned) == 2 and (
        abs(start_mm[0] - goal_mm[0]) > 1e-6 and
        abs(start_mm[1] - goal_mm[1]) > 1e-6
    ):
        if abs(first_dx) > 1e-6 and abs(first_dy) <= 1e-6:
            aligned.insert(1, (goal_mm[0], start_mm[1]))
        elif abs(first_dy) > 1e-6 and abs(first_dx) <= 1e-6:
            aligned.insert(1, (start_mm[0], goal_mm[1]))

    if len(aligned) > 2:
        if abs(first_dx) > 1e-6 and abs(first_dy) <= 1e-6:
            aligned[1] = (aligned[1][0], start_mm[1])
        elif abs(first_dy) > 1e-6 and abs(first_dx) <= 1e-6:
            aligned[1] = (start_mm[0], aligned[1][1])

        if abs(last_dx) > 1e-6 and abs(last_dy) <= 1e-6:
            aligned[-2] = (aligned[-2][0], goal_mm[1])
        elif abs(last_dy) > 1e-6 and abs(last_dx) <= 1e-6:
            aligned[-2] = (goal_mm[0], aligned[-2][1])

    result: list[tuple[float, float]] = []
    for point in aligned:
        if not result or point != result[-1]:
            result.append(point)
    return result


def _simplify_path(path: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(path) <= 2:
        return path
    simplified = [path[0]]
    previous_direction: tuple[int, int] | None = None
    for index in range(1, len(path)):
        current = path[index]
        previous = path[index - 1]
        direction = (
            0 if current[0] == previous[0] else (1 if current[0] > previous[0] else -1),
            0 if current[1] == previous[1] else (1 if current[1] > previous[1] else -1),
        )
        if previous_direction is not None and direction != previous_direction:
            simplified.append(previous)
        previous_direction = direction
    simplified.append(path[-1])
    return simplified
