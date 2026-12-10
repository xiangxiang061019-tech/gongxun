"""Detect occlusion shadows left by low-reflectivity obstacles."""

from __future__ import annotations

from dataclasses import dataclass
import math
import statistics
from typing import Sequence

from .obstacle_utils import (
    cluster_extent,
    cluster_points,
)


@dataclass(frozen=True)
class AngleProfile:
    angle_min: float
    angle_increment: float
    presence_rate: tuple[float, ...]
    median_range: tuple[float | None, ...]
    median_intensity: tuple[float | None, ...]


@dataclass(frozen=True)
class ShadowObstacle:
    start_index: int
    end_index: int
    center_angle: float
    angular_width: float
    estimated_range: float
    background_range_left: float
    background_range_right: float
    confidence: float


@dataclass(frozen=True)
class DirectObstacle:
    center_angle: float
    distance: float
    intensity: float
    point_count: int
    frame_count: int
    extent: float
    confidence: float


def align_profile_to_reference(
    reference: AngleProfile,
    current: AngleProfile,
    *,
    minimum_pair_rate: float = 0.10,
    maximum_shift_deg: float = 60.0,
) -> tuple[AngleProfile, float, float]:
    """Align a rotated scan profile to a reference profile.

    Returns the aligned profile, estimated clockwise rotation in radians, and
    normalized profile mismatch. A low mismatch indicates that the remaining
    angle-dependent differences can be interpreted as obstacles or occlusions.
    """

    bins = len(reference.presence_rate)
    if bins != len(current.presence_rate):
        raise ValueError("profile lengths differ")
    maximum_shift = min(
        bins // 2,
        max(1, round(math.radians(maximum_shift_deg) / abs(
            current.angle_increment
        ))),
    )
    best_score = math.inf
    best_shift = 0
    for shift in range(-maximum_shift, maximum_shift + 1):
        total_error = 0.0
        pairs = 0
        for index in range(bins):
            reference_rate = reference.presence_rate[index]
            current_rate = current.presence_rate[(index + shift) % bins]
            if (
                reference_rate < minimum_pair_rate
                or current_rate < minimum_pair_rate
            ):
                continue
            total_error += (reference_rate - current_rate) ** 2
            pairs += 1
        if pairs < bins * 0.20:
            continue
        score = total_error / pairs
        if score < best_score:
            best_score = score
            best_shift = shift
    aligned = AngleProfile(
        angle_min=reference.angle_min,
        angle_increment=reference.angle_increment,
        presence_rate=tuple(
            current.presence_rate[(index + best_shift) % bins]
            for index in range(bins)
        ),
        median_range=tuple(
            current.median_range[(index + best_shift) % bins]
            for index in range(bins)
        ),
        median_intensity=tuple(
            current.median_intensity[(index + best_shift) % bins]
            for index in range(bins)
        ),
    )
    shift_radians = best_shift * current.angle_increment
    return aligned, shift_radians, best_score


def profile_to_dict(profile: AngleProfile) -> dict:
    return {
        "angle_min": profile.angle_min,
        "angle_increment": profile.angle_increment,
        "presence_rate": list(profile.presence_rate),
        "median_range": list(profile.median_range),
        "median_intensity": list(profile.median_intensity),
    }


def profile_from_dict(payload: dict) -> AngleProfile:
    return AngleProfile(
        angle_min=float(payload["angle_min"]),
        angle_increment=float(payload["angle_increment"]),
        presence_rate=tuple(float(value) for value in payload["presence_rate"]),
        median_range=tuple(
            None if value is None else float(value)
            for value in payload["median_range"]
        ),
        median_intensity=tuple(
            None if value is None else float(value)
            for value in payload["median_intensity"]
        ),
    )


def build_angle_profile(scans: Sequence[object]) -> AngleProfile:
    if not scans:
        raise ValueError("at least one LaserScan is required")
    first = scans[0]
    bins = len(first.ranges)
    range_values: list[list[float]] = [[] for _ in range(bins)]
    intensity_values: list[list[float]] = [[] for _ in range(bins)]
    for scan in scans:
        if (
            len(scan.ranges) != bins
            or not math.isclose(
                scan.angle_min,
                first.angle_min,
                rel_tol=0.0,
                abs_tol=1e-6,
            )
            or not math.isclose(
                scan.angle_increment,
                first.angle_increment,
                rel_tol=0.0,
                abs_tol=1e-9,
            )
        ):
            raise ValueError("LaserScan frames have incompatible geometry")
        for index, distance in enumerate(scan.ranges):
            if math.isfinite(distance):
                range_values[index].append(float(distance))
                if (
                    index < len(scan.intensities)
                    and math.isfinite(scan.intensities[index])
                ):
                    intensity_values[index].append(
                        float(scan.intensities[index])
                    )
    return AngleProfile(
        angle_min=float(first.angle_min),
        angle_increment=float(first.angle_increment),
        presence_rate=tuple(len(values) / len(scans) for values in range_values),
        median_range=tuple(
            statistics.median(values) if values else None
            for values in range_values
        ),
        median_intensity=tuple(
            statistics.median(values) if values else None
            for values in intensity_values
        ),
    )


def detect_direct_obstacles(
    scans: Sequence[object],
    *,
    background: AngleProfile | None = None,
    voxel_size_m: float = 0.03,
    cluster_distance_m: float = 0.08,
    minimum_voxels: int = 2,
    minimum_hits: int = 4,
    minimum_frame_count: int = 2,
    minimum_range_m: float = 0.15,
    maximum_range_m: float = 6.0,
    maximum_extent_m: float = 0.20,
    maximum_intensity: float = 80.0,
    minimum_confidence: float = 0.60,
) -> list[DirectObstacle]:
    if not scans:
        return []
    step = max(1, math.ceil(len(scans) / 60))
    voxel_stats: dict[tuple[int, int], dict] = {}
    for frame_id, scan in enumerate(scans[::step]):
        frame_voxels: set[tuple[int, int]] = set()
        frame_intensities: dict[tuple[int, int], list[float]] = {}
        upper_range = min(float(scan.range_max), maximum_range_m)
        for index, distance in enumerate(scan.ranges):
            if (
                not math.isfinite(distance)
                or distance < max(float(scan.range_min), minimum_range_m)
                or distance > upper_range
            ):
                continue
            angle = scan.angle_min + index * scan.angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            key = (
                math.floor(x / voxel_size_m),
                math.floor(y / voxel_size_m),
            )
            intensity = (
                float(scan.intensities[index])
                if index < len(scan.intensities)
                and math.isfinite(scan.intensities[index])
                else math.nan
            )
            frame_voxels.add(key)
            if math.isfinite(intensity):
                frame_intensities.setdefault(key, []).append(intensity)
        for key in frame_voxels:
            stats = voxel_stats.setdefault(
                key,
                {
                    "hits": 0,
                    "frame_ids": set(),
                    "intensity_sum": 0.0,
                    "intensity_count": 0,
                },
            )
            stats["hits"] += 1
            stats["frame_ids"].add(frame_id)
            values = frame_intensities.get(key, [])
            stats["intensity_sum"] += sum(values)
            stats["intensity_count"] += len(values)
    points = [
        (
            (column + 0.5) * voxel_size_m,
            (row + 0.5) * voxel_size_m,
            (
                stats["intensity_sum"] / stats["intensity_count"]
                if stats["intensity_count"]
                else math.nan
            ),
            stats["hits"],
            frozenset(stats["frame_ids"]),
        )
        for (column, row), stats in voxel_stats.items()
    ]

    results: list[DirectObstacle] = []
    for cluster in cluster_points(
        points, cluster_distance_m, minimum_voxels
    ):
        frame_ids = {
            frame_id for point in cluster for frame_id in point[4]
        }
        frame_count = len(frame_ids)
        hit_count = sum(point[3] for point in cluster)
        extent = cluster_extent(cluster)
        intensities = [
            point[2] for point in cluster if math.isfinite(point[2])
        ]
        intensity = (
            statistics.fmean(intensities) if intensities else math.nan
        )
        if (
            frame_count < minimum_frame_count
            or hit_count < minimum_hits
            or extent > maximum_extent_m
            or not math.isfinite(intensity)
            or intensity > maximum_intensity
        ):
            continue
        total_hits = sum(point[3] for point in cluster)
        center_x = sum(point[0] * point[3] for point in cluster) / total_hits
        center_y = sum(point[1] * point[3] for point in cluster) / total_hits
        distance = math.hypot(center_x, center_y)
        angle = math.atan2(center_y, center_x)
        if background is not None:
            center_index = round(
                (angle - background.angle_min) / background.angle_increment
            )
            matches_background = False
            for offset in range(-2, 3):
                index = (
                    center_index + offset
                ) % len(background.presence_rate)
                background_range = background.median_range[index]
                if (
                    background.presence_rate[index] >= 0.25
                    and background_range is not None
                    and abs(background_range - distance) <= 0.20
                ):
                    matches_background = True
                    break
            if matches_background:
                continue
        confidence = min(
            1.0,
            0.55 * min(1.0, frame_count / max(1, len(scans) // 3))
            + 0.25 * min(1.0, hit_count / 12.0)
            + 0.20 * max(0.0, 1.0 - extent / maximum_extent_m),
        )
        if confidence < minimum_confidence:
            continue
        results.append(
            DirectObstacle(
                center_angle=angle,
                distance=distance,
                intensity=intensity,
                point_count=hit_count,
                frame_count=frame_count,
                extent=extent,
                confidence=confidence,
            )
        )
    results.sort(key=lambda obstacle: obstacle.distance)
    return results


def detect_shadow_obstacles(
    background: AngleProfile,
    current: AngleProfile,
    *,
    obstacle_diameter_m: float = 0.050,
    minimum_background_rate: float = 0.25,
    minimum_edge_background_rate: float = 0.10,
    maximum_current_rate: float = 0.05,
    minimum_edge_current_rate: float = 0.15,
    maximum_gap_bins: int = 2,
    edge_search_bins: int = 8,
    minimum_width_deg: float = 0.8,
    maximum_width_deg: float = 30.0,
    minimum_estimated_range_m: float = 0.15,
    maximum_estimated_range_m: float = 6.0,
    maximum_edge_range_jump_m: float = 0.60,
    align_rotation: bool = False,
    maximum_alignment_deg: float = 60.0,
    minimum_confidence: float = 0.60,
) -> list[ShadowObstacle]:
    """Return angular arcs that disappeared from a previously visible surface.

    The obstacle diameter and arc width provide a coarse range estimate for
    targets, such as matte black cylinders, that do not return stable direct
    measurements. A clean background profile is required because a permanently
    blind sector cannot be distinguished from an obstacle from one scan alone.
    """

    if (
        len(background.presence_rate) != len(current.presence_rate)
        or not math.isclose(
            background.angle_min,
            current.angle_min,
            rel_tol=0.0,
            abs_tol=1e-6,
        )
        or not math.isclose(
            background.angle_increment,
            current.angle_increment,
            rel_tol=0.0,
            abs_tol=1e-9,
        )
    ):
        raise ValueError("background and current profiles are incompatible")
    if align_rotation:
        current, _shift, _score = align_profile_to_reference(
            background,
            current,
            maximum_shift_deg=maximum_alignment_deg,
        )
    if obstacle_diameter_m <= 0.0:
        raise ValueError("obstacle diameter must be positive")
    if maximum_gap_bins < 0:
        raise ValueError("maximum gap bins must be non-negative")

    bins = len(current.presence_rate)
    marked = {
        index
        for index in range(bins)
        if (
            background.presence_rate[index] >= minimum_background_rate
            and current.presence_rate[index] <= maximum_current_rate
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

    results: list[ShadowObstacle] = []
    for positions_in_group in groups:
        start_index = (first_unmarked + positions_in_group[0]) % bins
        end_index = (first_unmarked + positions_in_group[-1]) % bins
        absolute_group_indices = {
            (first_unmarked + position) % bins
            for position in positions_in_group
        }
        span_bins = positions_in_group[-1] - positions_in_group[0] + 1
        width = span_bins * abs(current.angle_increment)
        width_deg = math.degrees(width)
        if not minimum_width_deg <= width_deg <= maximum_width_deg:
            continue

        left_index = (start_index - 1) % bins
        right_index = (end_index + 1) % bins
        left_edge = _find_returning_edge(
            background,
            current,
            left_index,
            direction=-1,
            search_bins=edge_search_bins,
            minimum_background_rate=minimum_edge_background_rate,
            minimum_current_rate=minimum_edge_current_rate,
            gap_indices=absolute_group_indices,
        )
        right_edge = _find_returning_edge(
            background,
            current,
            right_index,
            direction=1,
            search_bins=edge_search_bins,
            minimum_background_rate=minimum_edge_background_rate,
            minimum_current_rate=minimum_edge_current_rate,
            gap_indices=absolute_group_indices,
        )
        if left_edge is None or right_edge is None:
            continue
        left_background, left_current = left_edge
        right_background, right_current = right_edge
        if (
            abs(left_background - right_background)
            > maximum_edge_range_jump_m
        ):
            continue

        half_width = width / 2.0
        sine = math.sin(half_width)
        if sine <= 1e-9:
            continue
        estimated_range = obstacle_diameter_m / (2.0 * sine)
        if not (
            minimum_estimated_range_m
            <= estimated_range
            <= maximum_estimated_range_m
        ):
            continue
        if estimated_range >= min(left_background, right_background):
            continue

        center_position = (
            positions_in_group[0] + positions_in_group[-1]
        ) / 2.0
        center_index = (first_unmarked + center_position) % bins
        center_angle = current.angle_min + center_index * (
            current.angle_increment
        )
        background_quality = statistics.fmean(
            background.presence_rate[index]
            for index in (
                (first_unmarked + position) % bins
                for position in positions_in_group
            )
        )
        edge_quality = min(left_current, right_current)
        confidence = max(0.0, min(1.0, 0.65 * background_quality + 0.35 * edge_quality))
        if confidence < minimum_confidence:
            continue
        results.append(
            ShadowObstacle(
                start_index=start_index,
                end_index=end_index,
                center_angle=center_angle,
                angular_width=width,
                estimated_range=estimated_range,
                background_range_left=left_background,
                background_range_right=right_background,
                confidence=confidence,
            )
        )
    return results


def _find_returning_edge(
    background: AngleProfile,
    current: AngleProfile,
    start_index: int,
    *,
    direction: int,
    search_bins: int,
    minimum_background_rate: float,
    minimum_current_rate: float,
    gap_indices: set[int],
) -> tuple[float, float] | None:
    bins = len(current.presence_rate)
    for offset in range(search_bins):
        index = (start_index + direction * offset) % bins
        if index in gap_indices:
            continue
        background_range = background.median_range[index]
        if (
            background.presence_rate[index] < minimum_background_rate
            or current.presence_rate[index] < minimum_current_rate
            or background_range is None
        ):
            continue
        return float(background_range), float(current.presence_rate[index])
    return None
