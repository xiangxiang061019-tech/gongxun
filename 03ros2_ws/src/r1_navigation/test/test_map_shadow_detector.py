import math

import pytest

from r1_navigation.map_shadow_detector import (
    MapGrid,
    detect_map_shadow_obstacles,
)
from r1_navigation.shadow_detector import AngleProfile


def make_ring_map(*, radius: float = 2.0, bins: int = 401) -> MapGrid:
    resolution = 0.02
    origin = -4.0
    data = []
    for row in range(bins):
        y = origin + (row + 0.5) * resolution
        for column in range(bins):
            x = origin + (column + 0.5) * resolution
            data.append(
                100 if abs(math.hypot(x, y) - radius) < resolution else 0
            )
    return MapGrid(
        width=bins,
        height=bins,
        resolution=resolution,
        origin_x=origin,
        origin_y=origin,
        origin_yaw=0.0,
        data=tuple(data),
    )


def make_scan_profile(
    *,
    missing: set[int],
    bins: int = 100,
    angle_min: float = -math.pi,
    angle_increment: float = 0.02,
) -> AngleProfile:
    return AngleProfile(
        angle_min=angle_min,
        angle_increment=angle_increment,
        presence_rate=tuple(
            0.0 if index in missing else 0.85 for index in range(bins)
        ),
        median_range=tuple(
            None if index in missing else 2.0 for index in range(bins)
        ),
        median_intensity=tuple(
            None if index in missing else 60.0 for index in range(bins)
        ),
    )


def test_map_shadow_detects_missing_sector_against_static_ring():
    obstacles = detect_map_shadow_obstacles(
        make_scan_profile(missing=set(range(40, 51))),
        make_ring_map(),
        sensor_x=0.0,
        sensor_y=0.0,
        sensor_yaw=0.0,
    )
    assert len(obstacles) == 1
    assert math.degrees(obstacles[0].angular_width) == pytest.approx(
        12.6, abs=1e-2
    )
    assert 0.22 < obstacles[0].estimated_range < 0.24
    assert obstacles[0].map_hit_left > 1.9
    assert obstacles[0].map_hit_right > 1.9


def test_map_shadow_ignores_visible_ring():
    obstacles = detect_map_shadow_obstacles(
        make_scan_profile(missing=set()),
        make_ring_map(),
        sensor_x=0.0,
        sensor_y=0.0,
        sensor_yaw=0.0,
    )
    assert obstacles == []


def test_map_shadow_requires_map_background():
    empty_map = MapGrid(
        width=401,
        height=401,
        resolution=0.02,
        origin_x=-4.0,
        origin_y=-4.0,
        origin_yaw=0.0,
        data=(0,) * (401 * 401),
    )
    obstacles = detect_map_shadow_obstacles(
        make_scan_profile(missing=set(range(40, 51))),
        empty_map,
        sensor_x=0.0,
        sensor_y=0.0,
        sensor_yaw=0.0,
    )
    assert obstacles == []
