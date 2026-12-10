from r1_mission.mission_definition import (
    StartZone,
    startup_scan_poses,
)


def test_zone2_departure_then_clockwise_scan_pose():
    start = StartZone(
        zone=2, name="启停区2", x=0.15, y=0.15, yaw_deg=0.0
    )
    departure, rotated = startup_scan_poses(
        start, departure_m=0.35, clockwise_deg=90.0
    )
    assert abs(departure.x - 0.50) < 1e-9
    assert abs(departure.y - 0.15) < 1e-9
    assert abs(departure.yaw_deg) < 1e-9
    assert abs(rotated.x - 0.50) < 1e-9
    assert abs(rotated.y - 0.15) < 1e-9
    assert abs(rotated.yaw_deg + 90.0) < 1e-9
