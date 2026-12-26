"""Straight-line supervision must reject genuine hazards even with an RK outlier."""
from types import SimpleNamespace as NS
import pytest
from r1_mission import mission_drive as md
from r1_mission.drive_plan import Field, Pose
from r1_mission.mission_drive import MissionDrive, CorridorStop, Reading
from r1_mission.wheel_progress import WheelProgress


def straight(monkeypatch):
    d = object.__new__(MissionDrive)
    d.field = Field([0]*10000, 100, 100, .02, Pose(0., 0., 0.), (.145, .140))
    d._leg_phase = 'f429_line'
    d._segment_leg = NS(parts=(NS(kind='line', peak=.75),))
    d._wheel_progress = WheelProgress()
    d._fast_frames = []
    d.wheel_feedback = (.94, dict(actual_valid_mask=15, actual_rpm_x10=(1190,-1190,1190,1190)))
    clock = NS(now=1.)
    monkeypatch.setattr(md, 'time', NS(monotonic=lambda:clock.now))
    s = NS(index=0, pose=Pose(1.40, 1., 0.), velocity=(.5, .01, .02), command=(.43, 0., 0.),
           token=8, tick_ms=18101, progress=.50, ops_age_ms=15, cross_track=0.,
           heading_error=0., predicted_cross=0., limit_flags=0)
    d._monitor_segments(Reading(s.pose, s.velocity, .985), s)
    clock.now = 1.04
    s.tick_ms = 18141
    s.pose = Pose(1.42, 1., 0.)
    return d, s, Reading(s.pose, (1.151, .03, .04), 1.015)


def test_one_immutable_sample_not_two_distinct_spikes(monkeypatch):
    d, s, reading = straight(monkeypatch)
    for _ in range(2):
        d._monitor_segments(reading, s)
        f = d._fast_frames[-1]
        assert f['rk_spike'] and f['rk_sweep_vx'] == pytest.approx(.80)
        assert f['predicted_mm'][0] < 4 < min(f['effective_predicted_mm'])
        assert f['predicted_mm'][1:] == f['effective_predicted_mm'][1:]
        assert f['ops'] == reading.velocity
    s.tick_ms += 20
    with pytest.raises(CorridorStop, match='净空'):
        d._monitor_segments(Reading(s.pose, reading.velocity, 1.035), s)


@pytest.mark.parametrize('case', ['wheels_stale', 'mask', 'bad_wheel', 'slip', 'old_tick',
                                  'board_old', 'board_fast', 'real_obstacle', 'request',
                                  'bad_heading', 'no_history', 'opposite', 'old_sample'])
def test_spike_does_not_bypass_other_evidence(monkeypatch, case):
    d, s, r = straight(monkeypatch)
    if case == 'wheels_stale':
        d.wheel_feedback = (.8, d.wheel_feedback[1])
    elif case == 'mask':
        d.wheel_feedback[1]['actual_valid_mask'] = 7
    elif case == 'bad_wheel':
        d.wheel_feedback[1]['actual_rpm_x10'] = (float('nan'),)*4
    elif case == 'slip':
        d.wheel_feedback[1]['actual_rpm_x10'] = (2400,-2400,2400,2400)
    elif case == 'old_tick':
        s.tick_ms = 18101
    elif case == 'board_old':
        s.ops_age_ms = 91
    elif case == 'board_fast':
        s.velocity = (.99,0.,0.)
    elif case == 'real_obstacle':
        d.field.boxes = [(1.87, 1., .06, .2)]
    elif case == 'request':
        s.command = (1.,0.,0.)
    elif case == 'bad_heading':
        s.pose = Pose(1.42,1.,.05)
    elif case == 'no_history':
        d._fast_frames = []
    elif case == 'opposite':
        s.velocity = (-.5,0.,0.)
    elif case == 'old_sample':
        r = Reading(r.pose,r.velocity,.97)
    with pytest.raises(CorridorStop, match='净空'):
        d._monitor_segments(r,s)
