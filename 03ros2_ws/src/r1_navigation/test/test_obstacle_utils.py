from r1_navigation.obstacle_utils import (
    cluster_centroid,
    cluster_extent,
    cluster_points,
    obstacle_ring,
)


def test_cluster_separates_nearby_points():
    points = [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0), (1.0, 1.0)]
    clusters = cluster_points(points, 0.12, 3)
    assert len(clusters) == 1
    assert cluster_centroid(clusters[0])[0] == 0.04


def test_extent_and_ring():
    points = [(0.0, 0.0), (0.03, 0.04)]
    assert cluster_extent(points) == 0.05
    ring = obstacle_ring((1.0, 2.0), 0.04)
    assert len(ring) == 12


def test_cluster_preserves_intensity_payload():
    points = [(0.0, 0.0, 7.0), (0.03, 0.04, 11.0)]
    clusters = cluster_points(points, 0.08, 2)
    assert clusters == [points]
    assert cluster_centroid(clusters[0]) == (0.015, 0.02)
    assert cluster_extent(clusters[0]) == 0.05
