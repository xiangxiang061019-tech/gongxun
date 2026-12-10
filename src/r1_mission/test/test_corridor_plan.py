from itertools import pairwise
import math
from pathlib import Path

import pytest
import yaml

from r1_mission.drive_plan import Field, Pose, distance, in_body, wrap
from r1_mission.mission_definition import load_mission_definition
from r1_mission.rounded_track import CORNER_CLEARANCE, round_tracks


SRC = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def mission():
    return load_mission_definition(SRC / "r1_mission/config/mission.yaml")


def map_field(obstacles=()):
    maps = SRC / "r1_navigation/maps"
    if not maps.is_dir():
        maps = SRC.parent / "testdata/maps"
    config = yaml.safe_load((maps / "competition_nominal.yaml").read_text())
    _, shape, _, raster = (maps / config["image"]).read_bytes().split(b"\n", 3)
    width, height = map(int, shape.split())
    cells = bytearray(
        254 if value == 0 else 0
        for row in reversed(range(height))
        for value in raster[row * width:(row + 1) * width]
    )
    resolution = config["resolution"]
    origin = Pose(*config["origin"])
    for x, y in obstacles:
        col = round((x - origin.x) / resolution)
        row = round((y - origin.y) / resolution)
        for j in range(row - 5, row + 5):
            cells[j * width + col - 5:j * width + col + 5] = b"\xfe" * 10
    return Field(cells, width, height, resolution, origin, (0.14, 0.14))


def pose(point):
    return Pose(point.x, point.y, math.radians(point.yaw_deg))


def assert_leg_checked(network, field, leg):
    assert field.permits(leg.start, leg.departure)
    assert field.permits(leg.approach, leg.goal)
    for a, b in pairwise(leg.poses()):
        assert field.permits(a, b)
    for a, b in leg.segments:
        assert (a.x == b.x and a.x in network.x
                or a.y == b.y and a.y in network.y)
        forward, lateral = in_body(b.x - a.x, b.y - a.y, a.yaw)
        assert forward > 0.0
        assert abs(lateral) < 1e-8
        assert abs(wrap(b.yaw - a.yaw)) < 1e-8
        assert field.permits(a, b, 0.012)


@pytest.mark.parametrize("zone", (1, 2))
def test_all_eight_checkpoints_use_checked_corridors(mission, zone):
    field = map_field()
    start = pose(mission.start_zones[zone])
    sequence = mission.checkpoint_sequence(zone)
    legs = []
    for checkpoint in sequence:
        goal = pose(checkpoint)
        leg = mission.corridors.plan(field, start, goal)
        assert leg is not None, checkpoint.stage
        assert leg.start == start and leg.goal == goal
        assert_leg_checked(mission.corridors, field, leg)
        legs.append(leg)
        start = goal
    # Raw material -> rough processing uses the central transverse lane.
    for index in (2, 5):
        assert len(legs[index].segments) == 1
        a, b = legs[index].segments[0]
        assert a.y == b.y == 1.20
    assert start == pose(mission.start_zones[zone])


def test_blocked_middle_lane_uses_other_corridors(mission):
    start, goal = map(pose, mission.checkpoints[1:3])
    field = map_field(((1.65, 1.20),))
    leg = mission.corridors.plan(field, start, goal)
    assert leg is not None
    assert len(leg.segments) > 1
    assert_leg_checked(mission.corridors, field, leg)
    assert any(a.y == b.y == mission.corridors.y[0] for a, b in leg.segments)


def test_isolated_station_does_not_fall_back_to_an_unchecked_path(mission):
    start, goal = map(pose, mission.checkpoints[1:3])
    field = map_field(((1.65, 1.20), (2.05, 0.75), (2.05, 1.65)))
    assert mission.corridors.plan(field, start, goal) is None


def test_raw_approach_corner_forms_one_tangent_track(mission):
    field = map_field()
    start, corner = Pose(1.20, 0.35, 0.0), Pose(2.05, 0.35, 0.0)
    join, end = Pose(2.05, 0.35, math.pi / 2), Pose(2.05, 1.20, math.pi / 2)
    (track,) = round_tracks(field, ((start, corner), (join, end)), mission.corridors.corner_radius)
    assert track.arc_count == 1
    assert track.poses[0] == start and track.poses[-1] == end
    arc = [(a, b) for a, b in pairwise(track.poses) if abs(wrap(b.yaw - a.yaw)) > 1e-4]
    assert distance(arc[0][0], corner) == pytest.approx(mission.corridors.corner_radius)
    for a, b in pairwise(track.poses):
        turn = wrap(b.yaw - a.yaw)
        forward, lateral = in_body(b.x - a.x, b.y - a.y, a.yaw + turn / 2)
        assert forward > 0 and abs(lateral) < 1e-9
    assert all(field.permits(a, b, CORNER_CLEARANCE) for a, b in arc)


def test_corner_that_cannot_keep_clearance_retains_checked_pivot(mission):
    field = map_field(((1.86, 0.54),))
    start, corner = Pose(1.20, 0.35, 0.0), Pose(2.05, 0.35, 0.0)
    join, end = Pose(2.05, 0.35, math.pi / 2), Pose(2.05, 1.20, math.pi / 2)
    assert all(field.permits(a, b) for a, b in pairwise((start, corner, join, end)))
    entry, exit = round_tracks(field, ((start, corner), (join, end)), mission.corridors.corner_radius)
    assert entry.arc_count == exit.arc_count == 0
    assert entry.poses[-1] == corner and exit.poses[0] == join


def test_recover_access_snaps_near_terminal_to_station_gate(mission):
    assert mission.corridors._access(Pose(1.1995, 2.0487, math.pi), True) == (
        Pose(1.20, 2.00, math.pi),
    )
    assert mission.corridors._access(Pose(0.352, 1.199, -math.pi / 2), True) == (
        Pose(0.40, 1.20, -math.pi / 2),
    )
    assert mission.corridors._access(Pose(2.0502, 1.1983, math.pi / 2), True) == (
        Pose(2.05, 1.20, math.pi / 2),
    )
