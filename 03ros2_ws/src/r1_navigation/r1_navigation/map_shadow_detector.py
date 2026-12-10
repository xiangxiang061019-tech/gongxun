"""Detect black obstacles that appear only as map-occlusion shadows."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .shadow_detector import AngleProfile


@dataclass(frozen=True)
class MapGrid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    data: tuple[int, ...]


@dataclass(frozen=True)
class MapShadowObstacle:
    start_angle: float
    end_angle: float
    center_angle: float
    angular_width: float
    estimated_range: float
    map_hit_left: float
    map_hit_right: float
    confidence: float


def detect_map_shadow_obstacles(
    current: AngleProfile,
    grid: MapGrid,
    *,
    sensor_x: float,
    sensor_y: float,
    sensor_yaw: float,
    obstacle_diameter_m: float = 0.050,
    maximum_current_rate: float = 0.05,
    minimum_edge_current_rate: float = 0.15,
    maximum_gap_bins: int = 2,
    edge_search_bins: int = 8,
    minimum_width_deg: float = 1.0,
    maximum_width_deg: float = 30.0,
    minimum_estimated_range_m: float = 0.15,
    maximum_range_m: float = 6.0,
    occupied_threshold: int = 65,
    minimum_confidence: float = 0.55,
) -> list[MapShadowObstacle]:
    bins = len(current.presence_rate)
    expected_ranges = []
    for index in range(bins):
        scan_angle = current.angle_min + index * current.angle_increment
        expected_ranges.append(
            raycast_occupancy(
                grid,
                sensor_x,
                sensor_y,
                sensor_yaw + scan_angle,
                maximum_range_m,
                occupied_threshold,
            )
        )

    marked = {
        index
        for index in range(bins)
        if (
            current.presence_rate[index] <= maximum_current_rate
            and expected_ranges[index] is not None
        )
    }
    if not marked:
        return []
    first_unmarked = next(
        (index for index in range(bins) if index not in marked),
        None,
    )
    if first_unmarked is None:
        return []

    positions = sorted((index - first_unmarked) % bins for index in marked)
    groups: list[list[int]] = []
    for position in positions:
        if not groups or position > groups[-1][-1] + maximum_gap_bins + 1:
            groups.append([position])
        else:
            groups[-1].append(position)

    results: list[MapShadowObstacle] = []
    for group in groups:
        start_index = (first_unmarked + group[0]) % bins
        end_index = (first_unmarked + group[-1]) % bins
        span_bins = group[-1] - group[0] + 1
        width = span_bins * abs(current.angle_increment)
        width_deg = math.degrees(width)
        if not minimum_width_deg <= width_deg <= maximum_width_deg:
            continue

        absolute_group = {
            (first_unmarked + position) % bins for position in group
        }
        left_edge = _find_current_edge(
            current,
            (start_index - 1) % bins,
            -1,
            edge_search_bins,
            minimum_edge_current_rate,
            absolute_group,
        )
        right_edge = _find_current_edge(
            current,
            (end_index + 1) % bins,
            1,
            edge_search_bins,
            minimum_edge_current_rate,
            absolute_group,
        )
        if left_edge is None or right_edge is None:
            continue
        left_map_range = expected_ranges[left_edge]
        right_map_range = expected_ranges[right_edge]
        if left_map_range is None or right_map_range is None:
            continue

        half_width = width / 2.0
        sine = math.sin(half_width)
        if sine <= 1e-9:
            continue
        estimated_range = obstacle_diameter_m / (2.0 * sine)
        if not (
            minimum_estimated_range_m
            <= estimated_range
            <= maximum_range_m
        ):
            continue
        if estimated_range >= min(left_map_range, right_map_range):
            continue

        center_position = (group[0] + group[-1]) / 2.0
        center_index = (first_unmarked + center_position) % bins
        center_scan_angle = current.angle_min + center_index * (
            current.angle_increment
        )
        center_world_angle = sensor_yaw + center_scan_angle
        point_x = sensor_x + estimated_range * math.cos(center_world_angle)
        point_y = sensor_y + estimated_range * math.sin(center_world_angle)
        if occupancy_at(grid, point_x, point_y) >= occupied_threshold:
            continue

        map_quality = min(1.0, min(left_map_range, right_map_range) / 6.0)
        edge_quality = min(
            current.presence_rate[left_edge],
            current.presence_rate[right_edge],
        )
        confidence = 0.55 * edge_quality + 0.45 * map_quality
        if confidence < minimum_confidence:
            continue
        start_angle = current.angle_min + start_index * (
            current.angle_increment
        )
        end_angle = current.angle_min + (end_index + 1) * (
            current.angle_increment
        )
        results.append(
            MapShadowObstacle(
                start_angle=start_angle,
                end_angle=end_angle,
                center_angle=center_scan_angle,
                angular_width=width,
                estimated_range=estimated_range,
                map_hit_left=left_map_range,
                map_hit_right=right_map_range,
                confidence=confidence,
            )
        )
    return results


def raycast_occupancy(
    grid: MapGrid,
    origin_x: float,
    origin_y: float,
    angle: float,
    maximum_range: float,
    occupied_threshold: int = 65,
) -> float | None:
    step = max(grid.resolution * 0.5, 0.01)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    distance = max(grid.resolution, 0.0)
    while distance <= maximum_range:
        value = occupancy_at(
            grid,
            origin_x + distance * cosine,
            origin_y + distance * sine,
        )
        if value < 0:
            return None
        if value >= occupied_threshold:
            return distance
        distance += step
    return None


def occupancy_at(grid: MapGrid, x: float, y: float) -> int:
    local_x = x - grid.origin_x
    local_y = y - grid.origin_y
    cosine = math.cos(grid.origin_yaw)
    sine = math.sin(grid.origin_yaw)
    map_x = cosine * local_x + sine * local_y
    map_y = -sine * local_x + cosine * local_y
    column = math.floor(map_x / grid.resolution)
    row = math.floor(map_y / grid.resolution)
    if (
        column < 0
        or row < 0
        or column >= grid.width
        or row >= grid.height
    ):
        return -1
    return grid.data[row * grid.width + column]


def _find_current_edge(
    current: AngleProfile,
    start_index: int,
    direction: int,
    search_bins: int,
    minimum_rate: float,
    excluded: set[int],
) -> int | None:
    bins = len(current.presence_rate)
    for offset in range(search_bins):
        index = (start_index + direction * offset) % bins
        if index in excluded:
            continue
        if current.presence_rate[index] >= minimum_rate:
            return index
    return None
