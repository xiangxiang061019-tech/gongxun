from __future__ import annotations

from math import ceil, floor

from .model import PlannerMap, Rect

GridPoint = tuple[int, int]


def grid_shape(plan_map: PlannerMap) -> tuple[int, int]:
    config = plan_map.config
    return (config.width_mm // config.grid_mm,
            config.height_mm // config.grid_mm)


def world_to_grid(plan_map: PlannerMap, point_mm: tuple[float, float]) -> GridPoint:
    grid_mm = plan_map.config.grid_mm
    nx, ny = grid_shape(plan_map)
    half_width = plan_map.config.robot_width_mm / 2.0
    half_length = plan_map.config.robot_length_mm / 2.0
    gx = int(point_mm[0] // grid_mm)
    gy = int(point_mm[1] // grid_mm)
    min_gx = int((half_width - grid_mm / 2.0 + grid_mm - 1e-9) // grid_mm)
    max_gx = int((plan_map.config.width_mm - half_width - grid_mm / 2.0) // grid_mm)
    min_gy = int((half_length - grid_mm / 2.0 + grid_mm - 1e-9) // grid_mm)
    max_gy = int((plan_map.config.height_mm - half_length - grid_mm / 2.0) // grid_mm)
    gx = max(min_gx, min(max_gx, gx, nx - 1))
    gy = max(min_gy, min(max_gy, gy, ny - 1))
    return gx, gy


def grid_to_world(plan_map: PlannerMap, point: GridPoint) -> tuple[float, float]:
    grid_mm = plan_map.config.grid_mm
    return ((point[0] + 0.5) * grid_mm, (point[1] + 0.5) * grid_mm)


def inflate_rect(plan_map: PlannerMap, rect: Rect) -> Rect:
    config = plan_map.config
    half_width = config.robot_width_mm / 2.0 + config.safety_margin_mm
    half_length = config.robot_length_mm / 2.0 + config.safety_margin_mm
    return Rect(
        rect.x_min_mm - half_width,
        rect.y_min_mm - half_length,
        rect.x_max_mm + half_width,
        rect.y_max_mm + half_length,
    )


def _cell_rect(plan_map: PlannerMap, point: GridPoint) -> Rect:
    grid_mm = plan_map.config.grid_mm
    x_min = point[0] * grid_mm
    y_min = point[1] * grid_mm
    return Rect(x_min, y_min, x_min + grid_mm, y_min + grid_mm)


def _rect_intersects_cell(rect: Rect, cell: Rect) -> bool:
    return rect.intersects(cell)


def build_blocked_grid(plan_map: PlannerMap) -> set[GridPoint]:
    nx, ny = grid_shape(plan_map)
    config = plan_map.config
    half_width = config.robot_width_mm / 2.0 + config.safety_margin_mm
    half_length = config.robot_length_mm / 2.0 + config.safety_margin_mm
    blocked: set[GridPoint] = set()
    for gx in range(nx):
        for gy in range(ny):
            center = grid_to_world(plan_map, (gx, gy))
            footprint = plan_map.robot_footprint(center)
            outside = (
                footprint.x_min_mm < 0.0 or footprint.y_min_mm < 0.0 or
                footprint.x_max_mm > plan_map.config.width_mm or
                footprint.y_max_mm > plan_map.config.height_mm
            )
            protected = Rect(
                center[0] - half_width,
                center[1] - half_length,
                center[0] + half_width,
                center[1] + half_length,
            )
            if outside or any(protected.intersects(rect)
                              for rect in plan_map.all_blocking_rects()):
                blocked.add((gx, gy))
    return blocked


def is_valid_grid_point(plan_map: PlannerMap, point: GridPoint) -> bool:
    nx, ny = grid_shape(plan_map)
    return 0 <= point[0] < nx and 0 <= point[1] < ny
