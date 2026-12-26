import math
from types import SimpleNamespace

import pytest

from r1_mission.wheel_progress import WheelProgress


def replay(*, reverse=False, frozen=False, single=False, yaw=0., mask=15,
           phase=None, brake=False, split=False, repeat=False):
    check = WheelProgress()
    results = []
    sign = -1 if reverse else 1
    c, s = math.cos(yaw), math.sin(yaw)
    for i in range(36):
        t = .02*i
        x = 0. if frozen else sign*.1*t
        y = 0.
        if single:
            x *= .5
            y = -x
        pose = SimpleNamespace(x=1.+c*x-s*y, y=1.+s*x+c*y, yaw=yaw)
        reading = SimpleNamespace(stamp=t, pose=pose)
        stamp = .1*(i//5)-.08 if not repeat else .02
        v = sign*255
        feedback = (stamp, dict(actual_valid_mask=mask, actual_rpm_x10=(v,-v,v,v)))
        result = check.update(phase or ('f429_reverse' if reverse else 'f429_line'),
                              i//12 if split else 0,
                              (0. if brake else sign*.1, 0., 0.), reading, feedback)
        if result:
            results.append(result)
    return results


@pytest.mark.parametrize('reverse', [True, False])
@pytest.mark.parametrize('yaw', [0., math.pi/2, -math.pi+.001])
def test_wheel_projection_with_delayed_diagnostics(reverse, yaw):
    normal = replay(reverse=reverse, yaw=yaw)
    assert normal and not any(r['inconsistent'] for r in normal)
    for row in normal:
        assert row['ops_mm'] == pytest.approx(row['wheel_mm'], abs=2.)
    for case in [dict(frozen=True), dict(single=True)]:
        rows = replay(reverse=reverse, yaw=yaw, **case)
        assert rows and rows[-1]['inconsistent']


@pytest.mark.parametrize('options', [
    dict(mask=7), dict(phase='f429_turn'), dict(phase='f429_slide'),
    dict(brake=True), dict(split=True), dict(repeat=True),
])
def test_insufficient_or_unrelated_samples_cannot_show_disagreement(options):
    assert not replay(frozen=True, **options)
