import math
from types import SimpleNamespace

import pytest

from r1_navigation.shadow_detector import (
    AngleProfile,
    build_angle_profile,
    detect_direct_obstacles,
    detect_shadow_obstacles,
    profile_from_dict,
    profile_to_dict,
)


def make_profile(
    *,
    bins: int = 100,
    angle_min: float = -math.pi,
    angle_increment: float = 0.02,
    missing: set[int] | None = None,
    baseline_missing: set[int] | None = None,
):
    missing = missing or set()
    baseline_missing = baseline_missing or set()
    return AngleProfile(
        angle_min=angle_min,
        angle_increment=angle_increment,
        presence_rate=tuple(
            0.0 if index in baseline_missing else 0.85
            for index in range(bins)
        ),
        median_range=tuple(
            None if index in baseline_missing else 1.0
            for index in range(bins)
        ),
        median_intensity=tuple(
            None if index in baseline_missing else 60.0
            for index in range(bins)
        ),
    )


def current_profile(
    background: AngleProfile, *, missing: set[int]
):
    return AngleProfile(
        angle_min=background.angle_min,
        angle_increment=background.angle_increment,
        presence_rate=tuple(
            0.0 if index in missing else value
            for index, value in enumerate(background.presence_rate)
        ),
        median_range=tuple(
            None if index in missing else value
            for index, value in enumerate(background.median_range)
        ),
        median_intensity=tuple(
            None if index in missing else value
            for index, value in enumerate(background.median_intensity)
        ),
    )


def test_detects_new_occlusion_arc_and_estimates_range():
    background = make_profile()
    current = current_profile(background, missing=set(range(40, 51)))
    obstacles = detect_shadow_obstacles(background, current)
    assert len(obstacles) == 1
    obstacle = obstacles[0]
    assert obstacle.start_index == 40
    assert obstacle.end_index == 50
    assert math.degrees(obstacle.angular_width) == pytest.approx(
        12.6, abs=1e-2
    )
    assert 0.22 < obstacle.estimated_range < 0.24
    assert obstacle.background_range_left == 1.0
    assert obstacle.background_range_right == 1.0


def test_ignores_existing_blind_sector():
    missing = set(range(40, 51))
    background = make_profile(baseline_missing=missing)
    current = current_profile(background, missing=missing)
    assert detect_shadow_obstacles(background, current) == []


def test_ignores_gap_without_returns_on_both_edges():
    background = make_profile()
    missing = set(range(40, 51)) | set(range(35, 61))
    current = current_profile(background, missing=missing)
    assert detect_shadow_obstacles(background, current) == []


def test_rejects_estimated_range_behind_background_surface():
    background = make_profile()
    current = current_profile(background, missing=set(range(40, 51)))
    background = AngleProfile(
        angle_min=background.angle_min,
        angle_increment=background.angle_increment,
        presence_rate=background.presence_rate,
        median_range=tuple(0.18 for _ in background.median_range),
        median_intensity=background.median_intensity,
    )
    assert detect_shadow_obstacles(background, current) == []


def test_profile_round_trip():
    profile = make_profile()
    assert profile_from_dict(profile_to_dict(profile)) == profile


def make_scan(
    ranges: list[float],
    intensities: list[float] | None = None,
) -> SimpleNamespace:
    return SimpleNamespace(
        ranges=ranges,
        intensities=intensities or [10.0] * len(ranges),
        angle_min=-math.pi,
        angle_increment=0.02,
        range_min=0.15,
        range_max=10.0,
    )


def test_detects_repeated_direct_return():
    scans = []
    for _ in range(10):
        ranges = [math.inf] * 100
        ranges[55] = 1.0
        ranges[56] = 1.0
        scans.append(make_scan(ranges))
    obstacles = detect_direct_obstacles(scans)
    assert len(obstacles) == 1
    assert obstacles[0].distance == pytest.approx(1.0, abs=0.03)
    assert obstacles[0].frame_count == 10


def test_background_rejects_repeated_direct_return():
    scans = []
    for _ in range(10):
        ranges = [math.inf] * 100
        ranges[55] = 1.0
        ranges[56] = 1.0
        scans.append(make_scan(ranges))
    background = build_angle_profile(scans)
    assert detect_direct_obstacles(scans, background=background) == []
