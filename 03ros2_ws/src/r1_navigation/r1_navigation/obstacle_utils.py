"""Small pure-Python geometry helpers for startup obstacle capture."""

import math
from collections.abc import Sequence
from typing import TypeVar


PointT = TypeVar("PointT", bound=Sequence[float])


def cluster_points(
    points: list[PointT],
    distance_m: float,
    minimum_points: int,
) -> list[list[PointT]]:
    if not points or distance_m <= 0.0:
        return []
    cell = distance_m
    grid: dict[tuple[int, int], list[int]] = {}
    for index, point in enumerate(points):
        x, y = point[0], point[1]
        grid.setdefault((math.floor(x / cell), math.floor(y / cell)), []).append(
            index
        )

    parent = list(range(len(points)))

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left: int, right: int) -> None:
        a, b = find(left), find(right)
        if a != b:
            parent[b] = a

    limit2 = distance_m * distance_m
    for (cx, cy), indices in grid.items():
        for nx in range(cx - 1, cx + 2):
            for ny in range(cy - 1, cy + 2):
                neighbours = grid.get((nx, ny), ())
                for left in indices:
                    lx, ly = points[left][0], points[left][1]
                    for right in neighbours:
                        if left >= right:
                            continue
                        rx, ry = points[right][0], points[right][1]
                        if (lx - rx) ** 2 + (ly - ry) ** 2 <= limit2:
                            union(left, right)

    groups: dict[int, list[tuple[float, float]]] = {}
    for index, point in enumerate(points):
        groups.setdefault(find(index), []).append(point)
    return [
        group for group in groups.values() if len(group) >= minimum_points
    ]


def cluster_extent(points: Sequence[Sequence[float]]) -> float:
    if not points:
        return 0.0
    diameter = 0.0
    for left_index, left in enumerate(points):
        lx, ly = left[0], left[1]
        for right in points[left_index + 1 :]:
            rx, ry = right[0], right[1]
            diameter = max(diameter, math.hypot(lx - rx, ly - ry))
    return diameter


def cluster_centroid(
    points: Sequence[Sequence[float]],
) -> tuple[float, float]:
    if not points:
        return 0.0, 0.0
    return (
        sum(point[0] for point in points) / len(points),
        sum(point[1] for point in points) / len(points),
    )


def obstacle_ring(
    center: tuple[float, float], radius_m: float, samples: int = 12
) -> list[tuple[float, float]]:
    return [
        (
            center[0] + radius_m * math.cos(2.0 * math.pi * index / samples),
            center[1] + radius_m * math.sin(2.0 * math.pi * index / samples),
        )
        for index in range(samples)
    ]
