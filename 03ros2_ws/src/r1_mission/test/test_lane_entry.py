"""Feedback handoff, turn synchronization and lateral fault checks without ROS."""

import math
from types import SimpleNamespace

import pytest

from r1_mission.drive_plan import Pose
from r1_mission.fast_route import FastLeg, FastTracker, motion
from r1_mission.ops_arc import LaneEntry


ORIGIN = Pose(0., 0., 0.)
ZERO = (0., 0., 0.)


@pytest.mark.parametrize("pose, velocity, predicted", [
    (Pose(0., -.014, 0.), ZERO, ORIGIN),
    (ORIGIN, (0., .018, 0.), ORIGIN),
    (Pose(0., 0., .016), (.5, .010, 0.), ORIGIN),
    (Pose(0., 0., .020), ZERO, ORIGIN),
    (ORIGIN, (0., 0., -.09), ORIGIN),
    (ORIGIN, ZERO, Pose(0., .006, 0.)),
    (ORIGIN, ZERO, Pose(0., 0., .025)),
])
def test_alignment_requires_continuous_measured_and_pending_motion_agreement(pose, velocity, predicted):
    gate = LaneEntry()
    assert not gate.ready(1, ORIGIN, ORIGIN, ZERO, 0.)
    assert not gate.ready(1, ORIGIN, ORIGIN, ZERO, .05)
    assert not gate.ready(1, ORIGIN, pose, velocity, .1, predicted)
    for stamp in (.12, .14, .16, .18, .20):
        assert not gate.ready(1, ORIGIN, ORIGIN, ZERO, stamp)
    assert gate.ready(1, ORIGIN, ORIGIN, ZERO, .22)
    assert not gate.ready(2, ORIGIN, ORIGIN, ZERO, .24)


def test_two_isolated_samples_cannot_release_the_lane():
    gate = LaneEntry()
    assert not gate.ready(1, ORIGIN, ORIGIN, ZERO, 0.)
    assert not gate.ready(1, ORIGIN, ORIGIN, ZERO, .12)


def tracker_for_turn(reverse=False):
    start = Pose(0., 0., -math.pi / 2)
    goal = Pose(-1. if reverse else 1., 0., 0.)
    pivot = motion('turn', (start, ORIGIN), 2., 3.8)
    line = motion('reverse' if reverse else 'line', (ORIGIN, goal), .45, .95)
    field = SimpleNamespace(permits=lambda *_: True)
    tracker = FastTracker(FastLeg('test', start, goal, (pivot, line)), field)
    tracker.elapsed = pivot.duration + .001
    return tracker


def step(tracker, pose, stamp):
    reading = SimpleNamespace(pose=pose, velocity=ZERO, stamp=stamp)
    return tracker.command(reading, [(stamp - i * .05, ZERO) for i in range(5, -1, -1)])


@pytest.mark.parametrize('reverse', [False, True])
@pytest.mark.parametrize('offset', [-.014, .014])
def test_turn_drift_is_corrected_without_advancing_the_reference(reverse, offset):
    tracker = tracker_for_turn(reverse)
    before = tracker.elapsed
    for i in range(15):
        vx, vy, _ = step(tracker, Pose(0., offset, 0.), i * .02)
        assert tracker.waiting and abs(vx) < .001 and vy * offset < 0.
    assert tracker.elapsed == before
    for i in range(15, 21):
        vx, _, _ = step(tracker, ORIGIN, i * .02)
    assert not tracker.waiting
    assert vx < 0. if reverse else vx > 0.


def test_lateral_stop_and_stale_feedback_are_preserved():
    tracker = tracker_for_turn()
    with pytest.raises(ValueError, match='lost path|lane entry offset'):
        step(tracker, Pose(0., .026, 0.), 1.)
    with pytest.raises(ValueError, match='missing velocity smoother'):
        tracker.command(SimpleNamespace(pose=ORIGIN, velocity=ZERO, stamp=1.02), [(0., ZERO)])


def test_station_turn_waits_for_translation_when_side_motion_lags():
    end = Pose(.068, 0., math.pi / 2)
    part = motion('turn', (ORIGIN, end), 1.68, 3.8)
    tracker = FastTracker(FastLeg('test', ORIGIN, end, (part,)), None)
    tracker.elapsed = part.duration / 2
    ref = part.sample(tracker.elapsed)
    lagging = ref._replace(x=ref.x - .010)
    step(tracker, lagging, 1.)
    vx, vy, wz = step(tracker, lagging, 1.02)
    assert tracker.elapsed == part.duration / 2
    assert vx > 0. and vy < 0. and abs(wz) < 1e-8
    assert step(tracker, ref, 1.04)[2] > 0.
