import math
import time

import pytest

from r1_mission.drive_plan import GoalYawController, Pose
from r1_mission.mission_drive import MissionDrive, Reading
from r1_mission.profile_tracker import TrackProfile


def stopped_drive(pose):
    drive = object.__new__(MissionDrive)
    drive.goal_yaw = GoalYawController()
    drive.settled = False
    drive.deadline = time.monotonic() + 1.0
    drive._read = lambda check=True: Reading(pose, (0.0, 0.0, 0.0), 1.0)
    drive._publish_stop = lambda: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not publish another stop")
    )
    drive._stopped = lambda: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not run the stop dwell")
    )
    drive._command = lambda *_: (_ for _ in ()).throw(
        AssertionError("an already stopped pose must not command motion")
    )
    return drive


def test_dock_is_a_noop_when_already_stopped_at_target():
    target = Pose(1.2, 0.3, math.radians(90.0))
    drive = stopped_drive(target)
    drive._dock(target, False)
    assert drive.settled


def test_dock_sequence_does_not_stop_at_a_completed_terminal_pose():
    target = Pose(1.2, 0.3, math.radians(90.0))
    drive = stopped_drive(target)
    drive._dock_sequence((target,), False)
    assert drive.settled


def test_track_profile_ignores_ops_velocity_spikes():
    radius = 0.50
    poses = tuple(
        Pose(
            radius * math.sin(distance / radius),
            radius * (1.0 - math.cos(distance / radius)),
            distance / radius,
        )
        for distance in (index * 0.005 for index in range(158))
    )
    pose = Pose(
        radius * math.sin(0.20 / radius),
        radius * (1.0 - math.cos(0.20 / radius)),
        0.20 / radius,
    )
    quiet = TrackProfile(poses, vx_max=0.40, wz_curve=1.0)
    spiking = TrackProfile(poses, vx_max=0.40, wz_curve=1.0)

    expected = quiet.command(pose, 0.0)
    actual = spiking.command(pose, 1.5)

    assert actual == pytest.approx(expected)


def test_goal_yaw_controller_keeps_turn_sign_across_180_boundary():
    ctrl = GoalYawController()
    ctrl.reset(0.0)
    first = ctrl.command(math.radians(179.9), 0.0, 0.0)
    second = ctrl.command(math.radians(-179.9), 0.0, 0.02)
    assert first < 0.0 and second < 0.0
