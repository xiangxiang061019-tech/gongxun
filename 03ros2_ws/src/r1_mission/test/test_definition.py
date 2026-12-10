from pathlib import Path

import math

from r1_mission.mission_definition import (
    load_mission_definition,
    map_to_odom_yaw,
)


def test_mission_has_two_start_zones_and_eight_checkpoints():
    root = Path(__file__).resolve().parents[1]
    mission = load_mission_definition(root / "config" / "mission.yaml")
    assert set(mission.start_zones) == {1, 2}
    assert len(mission.checkpoints) == 8
    assert mission.start_zones[1].yaw_deg == 90.0
    assert mission.start_zones[2].yaw_deg == 90.0


def test_return_checkpoint_follows_selected_start_zone():
    root = Path(__file__).resolve().parents[1]
    mission = load_mission_definition(root / "config" / "mission.yaml")
    sequence1 = mission.checkpoint_sequence(1)
    sequence2 = mission.checkpoint_sequence(2)
    assert (sequence1[-1].x, sequence1[-1].y) == (2.25, 0.15)
    assert (sequence2[-1].x, sequence2[-1].y) == (0.15, 0.15)
    assert sequence1[-1].yaw_deg == mission.start_zones[1].yaw_deg
    assert sequence2[-1].yaw_deg == mission.start_zones[2].yaw_deg


def test_map_to_odom_compensates_ops_reset_heading():
    root = Path(__file__).resolve().parents[1]
    mission = load_mission_definition(root / "config" / "mission.yaml")
    yaw = map_to_odom_yaw(mission.start_zones[1], 0.0)
    assert math.degrees(yaw) == 90.0
