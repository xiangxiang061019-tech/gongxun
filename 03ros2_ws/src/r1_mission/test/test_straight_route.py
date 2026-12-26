"""End-to-end geometry and the S2-lock float32 payload envelope."""
from dataclasses import replace
import math
from pathlib import Path
import struct

import pytest

from r1_mission.drive_plan import Field, Pose, in_body, wrap, SWEEP_MARGIN
from r1_mission.fast_route import motion, plan_fast
from r1_mission.mission_definition import load_mission_definition


def model():
    mission = load_mission_definition(Path(__file__).resolve().parents[1] / 'config/mission.yaml')
    field = Field([0] * 240 * 240, 240, 240, .01, Pose(0., 0., 0.), (.145, .14))
    field.boxes = [(x, y, .225, .225) for x in (.775, 1.625) for y in (.775, 1.625)]
    field.boxes += [(.05, 1.2, .05, .29), (1.2, 2.35, .29, .05)]
    return mission, field


def pose(cp):
    return Pose(cp.x, cp.y, math.radians(cp.yaw_deg))


def f32(n):
    return struct.unpack('<f', struct.pack('<f', n))[0]


@pytest.mark.parametrize('zone', (1, 2))
@pytest.mark.parametrize('scale', (.75, .85, .90, 1.))
def test_straight_map(zone, scale):
    mission, field = model()
    start = origin = pose(mission.start_zones[zone])
    kinds = {
        'QR_SCAN': 'zone turn reverse' if zone == 1 else 'zone turn line',
        'RAW_PICK_1': 'line turn line',
        'ROUGH_1': 'turn line turn',
        'STORAGE_1': 'turn line turn line turn',
        'RAW_PICK_2': 'turn line turn line turn',
        'ROUGH_2': 'turn line turn',
        'STORAGE_2': 'turn line turn line turn',
        'RETURN_TO_START': 'turn line turn line turn zone',
    }
    limits = dict(line=(1., 1.95), reverse=(.9, 1.85), turn=(3.18, 5.95), slide=(.20, 1.30))
    longest = slides = 0
    assert SWEEP_MARGIN == .004
    for cp, expected in zip(mission.checkpoint_sequence(zone), kinds, strict=True):
        assert cp.stage == expected
        end = pose(cp)
        leg = plan_fast(mission.corridors, field, start, end, cp.stage, .9,
                        f429=True, speed_scale=scale)
        leg.validate(field, start)
        assert [p.kind for p in leg.parts] == kinds[expected].split()
        assert leg.start == start and leg.goal == end
        for p in leg.parts:
            a, b = p.points
            dx, dy = in_body(b.x-a.x, b.y-a.y, a.yaw)
            longest = max(longest, abs(dy))
            assert p.initial == p.final == p.sweep == 0.
            if p.kind == 'turn':
                assert a[:2] == b[:2]
                assert abs(wrap(b.yaw-a.yaw)) == pytest.approx(math.pi / 2)
            else:
                assert abs(wrap(b.yaw-a.yaw)) < 1e-6
            if p.kind == 'slide':
                slides += 1
                assert abs(dy) == pytest.approx(.090)
                assert abs(dx) < 1.e-6
            if p.kind in ('line', 'reverse'):
                assert abs(dy) < 1.e-6
                assert (dx > 0) == (p.kind == 'line')
            if p.kind == 'zone':
                assert p.length <= .20
                if cp.stage == 'QR_SCAN':
                    v, acc = .24, .95
                    assert dx > 0
                else:
                    v, acc = .121, .464
                    assert b.x-end.x == pytest.approx(.00200 if zone == 1 else -.00200)
                    assert b.y-end.y == pytest.approx(.00155)
                    assert field.permits(b, end, SWEEP_MARGIN)
                    assert dx < 0 and p.peak < .2
                    assert leg.start_margin(b) == SWEEP_MARGIN
            else:
                v,acc=limits[p.kind]
            assert p.acceleration == pytest.approx(acc*scale**2)
            assert p.peak == pytest.approx(scale*min(v, math.sqrt(acc*p.length)))
            v_max = {'turn': 3.2, 'slide': .50}.get(p.kind, 1.)
            assert 0. < f32(p.peak) <= f32(v_max)
            assert 0. < f32(p.acceleration) <= (6. if p.kind == 'turn' else 2.)
        start = end
    assert start == origin and slides == 0
    assert longest <= .160


def test_right_zone_cannot_fall_back_to_half_turn_or_obstructed_reverse():
    m, field = model()
    a, b = pose(m.start_zones[1]), pose(m.checkpoint_sequence(1)[0])
    args = (m.corridors, field, a, b, 'QR_SCAN')
    leg = plan_fast(*args, f429=True)
    assert leg.parts[-1].kind == 'reverse'
    with pytest.raises(ValueError):
        plan_fast(*args, .91, f429=True)
    with pytest.raises(ValueError):
        plan_fast(*args, .9, f429=False)
    with pytest.raises(ValueError):
        plan_fast(*args, .9, f429=True, speed_scale=.8)
    field.boxes.append((1.7, .3, .05, .05))
    with pytest.raises(ValueError, match='blocked'):
        plan_fast(*args, .9, f429=True)


@pytest.mark.parametrize('zone', (1, 2))
def test_home_reference_keeps_official_goal_and_rejects_an_unplanned_endpoint(zone):
    m, field = model()
    a, b = map(pose, m.checkpoint_sequence(zone)[-2:])
    leg = plan_fast(m.corridors, field, a, b, 'RETURN_TO_START', .9, f429=True)
    assert leg.goal == pose(m.start_zones[zone])
    p = leg.parts[-1]
    start, ref = p.points
    assert ref.y > b.y
    assert field.clearance(ref) > field.clearance(b) >= SWEEP_MARGIN
    bad = replace(p, points=(start, ref._replace(y=ref.y+.0005)))
    with pytest.raises(ValueError, match='misses target|sweep below'):
        replace(leg, parts=leg.parts[:-1]+(bad,)).validate(field, a)
    with pytest.raises(ValueError, match='misses target|sweep below'):
        replace(leg, goal=ref).validate(field, a)


@pytest.mark.parametrize('sign', (-1, 1))
def test_legacy_fixed_yaw_arc_math_remains_available(sign):
    # The straight route never requests it. Keep coverage for older callers.
    a = Pose(0., 0., 0.)
    b = Pose(.145, sign*.145, 0.)
    p = motion('arc', (a, b), .280, (.280**2-.170**2)/.310,
               .280, .170, sweep=sign*math.pi/2)
    assert p.length == pytest.approx(.145*math.pi/2)
    assert p.speed_at(.155) == pytest.approx(.170)
    for k in range(11):
        s = p.length*k/10
        sample = p.point_at(s)
        assert sample.yaw == a.yaw and p.project(sample, s) == pytest.approx(s)
        assert p.progress(p.time_at(s)) == pytest.approx(s, abs=1.e-7)
        assert p.speed_at(s) <= p.peak+1.e-6
