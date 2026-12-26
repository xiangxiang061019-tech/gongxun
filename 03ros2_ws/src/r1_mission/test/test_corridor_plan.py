from itertools import pairwise
import math
from pathlib import Path

import pytest
import yaml

from r1_mission.drive_plan import Field, Pose, distance, in_body, wrap
from r1_mission.lattice_plan import checked_leg
from r1_mission.mission_definition import load_mission_definition
from r1_mission.ops_arc import OpsArcController, center_speed_scale, stopping_clearance
from r1_mission.rounded_track import CORNER_CLEARANCE, round_tracks


SRC = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def mission():
    return load_mission_definition(SRC / "r1_mission/config/mission.yaml")


def map_field(obstacles=()):
    maps = SRC / "r1_navigation/maps"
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


@pytest.mark.parametrize("turn", (-1, 1))
def test_centered_arc_corrects_the_grid_and_turns_without_stopping(mission, turn):
    field = map_field()
    start = Pose(.4025, 1.2025, 0.0)
    corner = Pose(1.2025, 1.2025, 0.0)
    join = Pose(*corner[:2], turn * math.pi / 2)
    end = Pose(join.x, 1.2025 + turn * .8, join.yaw)
    axes = mission.corridors.center_axes(field)
    assert axes == (1.2, 1.2)
    leg = checked_leg(field, start, start, end, end, (start, corner, join, end),
                      radius=.24, center_axes=axes)
    (track,) = leg.tracks
    ((first, last),) = track.arc_spans
    assert all(p.y == 1.2 for p in track.poses[:first + 1])
    assert all(p.x == 1.2 for p in track.poses[last:])
    assert all(field.permits(a, b, .025) for a, b in pairwise(track.poses[first:last+1]))
    controller = OpsArcController(track)
    controller.progress = controller.s[first + 3]
    ref = track.poses[first + 3]
    (vx, vy, wz), left, near_arc = controller.command(ref, (.10, 0, 0), 1.0)
    assert near_arc and left == pytest.approx(0.0)
    assert 0.0 < math.hypot(vx, vy) <= .18
    assert 0.0 < turn * wz <= .90


def test_measured_footprint_can_reject_arc_without_removing_safe_pivot(mission):
    field = map_field()
    field.half_x = field.half_y = .15
    field.radius = math.hypot(.15, .15)
    start = Pose(.4025, 1.2025, 0)
    corner = Pose(1.2025, 1.2025, 0)
    join = Pose(*corner[:2], math.pi / 2)
    end = Pose(join.x, 2.0025, join.yaw)
    args = field, start, start, end, end, (start, corner, join, end)
    axes = mission.corridors.center_axes(field)
    leg = checked_leg(*args, radius=.24, center_axes=axes)
    assert len(leg.tracks) == 2 and not any(track.arc_spans for track in leg.tracks)
    assert field.permits(leg.tracks[0].poses[-1], leg.tracks[1].poses[0], .025)
    field.boxes.append((1.31, 1.31, .015, .015))
    with pytest.raises(ValueError, match="clearance|stopped turn"):
        checked_leg(*args, radius=.24, center_axes=axes)


def test_centering_gain_limits_and_braking_sweep():
    assert [center_speed_scale(v) for v in (.015, -.020, .025)] == pytest.approx([1, .5, 0])
    field = map_field()
    pose_ = Pose(.8, 1.2, 0)
    assert field.clearance(pose_) > .02
    assert stopping_clearance(field, pose_, (0, .25, 0)) < .02
    assert stopping_clearance(field, pose_, (.10, 0, 0)) > .02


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
