from __future__ import annotations

from heapq import heappop, heappush
from math import hypot

from .grid import GridPoint, is_valid_grid_point
from .model import PlannerMap


def _neighbors(point: GridPoint):
    x, y = point
    for dx, dy, cost in (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    ):
        yield (x + dx, y + dy), cost


def astar(
    plan_map: PlannerMap,
    start: GridPoint,
    goal: GridPoint,
    blocked: set[GridPoint],
) -> list[GridPoint]:
    if start in blocked or goal in blocked:
        return []
    if not is_valid_grid_point(plan_map, start) or not is_valid_grid_point(plan_map, goal):
        return []

    frontier: list[tuple[float, int, GridPoint]] = []
    sequence = 0
    heappush(frontier, (0.0, sequence, start))
    came_from: dict[GridPoint, GridPoint | None] = {start: None}
    cost_so_far: dict[GridPoint, float] = {start: 0.0}

    while frontier:
        _, _, current = heappop(frontier)
        if current == goal:
            return _reconstruct(came_from, goal)

        for neighbor, step_cost in _neighbors(current):
            if not is_valid_grid_point(plan_map, neighbor) or neighbor in blocked:
                continue
            new_cost = cost_so_far[current] + step_cost
            if new_cost >= cost_so_far.get(neighbor, float("inf")):
                continue
            cost_so_far[neighbor] = new_cost
            sequence += 1
            priority = new_cost + hypot(goal[0] - neighbor[0], goal[1] - neighbor[1])
            heappush(frontier, (priority, sequence, neighbor))
            came_from[neighbor] = current

    return []


def _reconstruct(
    came_from: dict[GridPoint, GridPoint | None],
    goal: GridPoint,
) -> list[GridPoint]:
    path: list[GridPoint] = []
    current: GridPoint | None = goal
    while current is not None:
        path.append(current)
        current = came_from[current]
    path.reverse()
    return path
