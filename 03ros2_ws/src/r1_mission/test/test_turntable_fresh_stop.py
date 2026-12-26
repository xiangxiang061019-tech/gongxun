"""Independent raw exposures, 3D camera projection and the two descent checks."""
from dataclasses import asdict
import json
import math
import random
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import load_workcell_poses
from r1_mission.below_grab import (
    BelowGrabConfig, DescentCheck, MaterialFrame, TurntableMovedAbort, WAIT_MOTION,
    jaw_at_pose, preview_below, wait_below,
)
from test_below_grab import make_poses
from test_turntable_3d import Camera, TABLE, BLOCK, tip

CIRCLE = (960., 330., 405.)


def row(u=960., v=540., color=1):
    return dict(color_id=color, center_x=u, center_y=v)


def frame(t, *rows, stamp=None):
    return MaterialFrame([dict(m, captured=t) for m in rows], t, stamp)


class Stream:
    """Poll the most recent exposure many times, never synthesise a new one."""
    def __init__(self, samples, timeout=2.):
        self.t = 0.
        self.samples = samples
        self.p = Camera().poses()
        self.p.below_grab.wait_timeout_s = timeout
        self.polls = self.stops = 0
        self.status = []
        self.cancel = math.inf

    def sleep(self, dt):
        self.t = round(self.t+dt, 9)

    def now(self):
        return self.t

    def read(self):
        self.polls += 1
        return next((image for ready, image in reversed(self.samples) if ready <= self.t), [])

    def check(self):
        self.stops += 1
        if self.t >= self.cancel:
            raise RuntimeError("STOP")

    def wait(self, motion=True, **kwargs):
        return wait_below(self.p, CIRCLE, 1, self.read, self.check, self.now, self.sleep, "红",
                          require_motion_first=motion, status=self.status.append, **kwargs)


def frames(points, start=.05, dt=.06):
    rows = []
    for i, pt in enumerate(points):
        t = round(start+i*dt, 8)
        rows.append((t, frame(t, *pt)))
    return rows


def test_defaults_and_no_file_migration(tmp_path):
    f, cal = tmp_path/"wc.json", tmp_path/"cal.json"
    cfg = load_workcell_poses(f, calibration_path=cal).below_grab
    assert not f.exists() and not cal.exists()
    assert (cfg.still_px, cfg.still_dwell_s, cfg.wait_timeout_s, cfg.motion_confirm_px,
            cfg.motion_speed_px_s, cfg.stop_speed_px_s, cfg.min_still_frames) == (10., .18, 35., 24., 45., 25., 4)
    old = dict(still_px=6., still_dwell_s=.25, wait_timeout_s=25.)
    original = json.dumps(dict(below_grab=old, unknown=[42])).encode()
    f.write_bytes(original)
    cfg = load_workcell_poses(f, calibration_path=cal).below_grab
    assert all(asdict(cfg)[k] == v for k, v in old.items()) and f.read_bytes() == original
    assert type(cfg.min_still_frames) is int and cfg.motion_confirm_px == 24.


@pytest.mark.parametrize("key,bad", [
    ("min_still_frames", 1), ("min_still_frames", 3.5), ("min_still_frames", False),
    ("min_still_frames", 121), ("motion_confirm_px", 0), ("motion_confirm_px", 1921),
    ("motion_confirm_px", math.nan), ("motion_speed_px_s", "inf"), ("motion_speed_px_s", None),
    ("motion_speed_px_s", True), ("motion_speed_px_s", 25.), ("stop_speed_px_s", 45.),
    ("stop_speed_px_s", -1.), ("stop_speed_px_s", []), ("still_px", 1921.),
    ("still_dwell_s", 121.), ("wait_timeout_s", 601.)])
def test_reject_invalid_config(tmp_path, key, bad):
    with pytest.raises(ValueError):
        BelowGrabConfig(**{key: bad}).validate(make_poses(tmp_path).limits)


@pytest.mark.parametrize("option,bad", [("min_timeout_s", -1.), ("min_timeout_s", False),
                                        ("min_timeout_s", math.nan), ("require_motion_first", 1)])
def test_reject_invalid_call_options(option, bad):
    p = Camera().poses()
    with pytest.raises(ValueError):
        wait_below(p, CIRCLE, 1, None, None, None, None, "红", **{option: bad})


@pytest.mark.parametrize("initial", [[], [()], [(row(v=260., color=3),)]])
def test_five_seconds_of_old_stop_not_a_new_window(initial):
    s = Stream(frames(initial + [(row(),)]*110, dt=.05), 5.1)
    with pytest.raises(RuntimeError, match=WAIT_MOTION):
        s.wait()
    assert s.t >= 5. and s.polls > 180 and s.status == [WAIT_MOTION]


def test_late_new_entry_respects_competition_floor_without_mutating_saved_timeout():
    s = Stream(frames([(), ()]+[(row(),)]*4, start=30.), timeout=.12)
    hit = s.wait(min_timeout_s=35.)
    assert 30.29 < hit["wait_s"] < 30.34 and s.p.below_grab.wait_timeout_s == .12
    assert hit["motion_reason"] == "entered_window"


def test_single_frame_preview_and_default_static_wait_are_separate():
    s = Stream(frames([(row(),)]*4))
    hit = preview_below(s.p, CIRCLE, frame(.01, row()), 1, .02)
    assert hit["ok"] and "frames" not in hit and "motion_reason" not in hit
    got = wait_below(s.p, CIRCLE, 1, s.read, s.check, s.now, s.sleep, "红")
    assert got["motion_reason"] == "not_required" and got["frames"] == 4
    assert got["dwell_s"] == pytest.approx(.18) and got["wait_s"] <= .26


@pytest.mark.parametrize("reason,lead,stop", [
    ("entered_window", [(), ()], (row(),)),
    ("entered_window", [(row(v=290.),)]*2, (row(),)),
    ("entered_window", [(row(color=5),)]*2, (row(),)),
    ("target_moved", [(row(925.),)], (row(),)),
    ("target_moved", [(row(v=260.),)], (row(),)),
    ("target_moved", [(row(940.),), (row(950.),)], (row(),)),
    ("disk_moved", [(row(), row(750., 250., 3))], (row(), row(780., 250., 3))),
    ("disk_moved", [(row(), row(760., 240., 6)), (row(), row(770., 240., 6))],
     (row(), row(780., 240., 6)))])
def test_first_eligible_exposure_returns_immediately(reason, lead, stop):
    trace = frames(lead + [stop]*6)
    s = Stream(trace)
    hit = s.wait()
    assert hit["motion_reason"] == reason
    assert hit["frames"] == 4 and hit["dwell_s"] == pytest.approx(.18)
    assert hit["captured"] == trace[len(lead)+3][0]
    assert hit["wait_s"]-hit["captured"] <= .02500001 and s.stops > s.polls
    assert WAIT_MOTION in s.status and reason in s.status[-1]


def test_slow_cumulative_motion_over_24_only():
    lead = [(row(930.+6*i),) for i in range(5)]
    samples = frames(lead + [(row(),)]*5, dt=.2)
    s = Stream(samples)
    hit = s.wait()
    assert hit["motion_reason"] == "target_moved" and hit["captured"] == samples[8][0]


@pytest.mark.parametrize("lead", [
    [(row(), row(1500., 100., 2)), (row(), row(1600., 100., 2))],
    [(row(), row(750., 240., 2)), (row(), row(800., 240., 5))],
    [(row(), row(750., 240., 2)), (row(),), (row(), row(800., 240., 2))],
    [(row(950.),), (row(960.),), (row(950.),)],
    [(row(950.),), (row(974.),)], [(row(950.),), ()],
    [(row(), row(760., 250., 3), row(845., 250., 3)),
     (row(), row(845., 250., 3), row(760., 250., 3))]])
def test_off_disk_unmatched_reversed_or_single_noise_never_confirms(lead):
    s = Stream(frames(lead + [lead[-1] or (row(950.),)]*12))
    with pytest.raises(RuntimeError, match=WAIT_MOTION):
        s.wait()


@pytest.mark.parametrize("kind", ["poll", "ros_repeat", "future", "old", "reverse", "empty_cache", "gap"])
def test_no_votes_from_cache_or_across_blackout(kind):
    sample = frame(.05, row(), stamp=1)
    fixed = dict(poll=[(.05, sample)],
                 ros_repeat=[(t, frame(t, row(), stamp=1)) for t in (.05,.12,.2,.28,.35)],
                 future=[(.05, frame(12., row()))],
                 old=[(t, frame(t-.61, row())) for t in (.05,.12,.2,.28,.35)],
                 reverse=[(.05, frame(.05, row())), (.15, frame(.15, row())),
                          (.25, frame(.12, row())), (.35, frame(.35, row()))],
                 empty_cache=[(.05, []), (.15, [])]+frames([(row(),)]*6, start=.2),
                 gap=frames([(row(),)]*3)+frames([(row(),)]*3, start=.8))
    s = Stream(fixed[kind], 1.3)
    with pytest.raises(RuntimeError, match="超时"):
        s.wait(motion=kind == "empty_cache")
    assert s.polls > 18 and s.stops > 60


def test_fresh_motion_required_again_after_camera_blackout():
    s = Stream(frames([(), (), (row(),)])+frames([(row(),)]*7, start=.9))
    with pytest.raises(RuntimeError, match=WAIT_MOTION):
        s.wait()


def test_jitter_within_anchor_and_adjacent_speed_caps():
    rng = random.Random(91)
    # Nonzero Hough noise on every independent centroid. The 0.21 s sampling
    # interval allows up to 5.25 px/step. Larger jumps must restart the clock.
    positions = [rng.uniform(-7., 7.) for _ in range(100)]
    assert max(positions) > 6.5 and min(positions) < -6.5
    points = [(row(960.+x),) for x in positions]
    trace = frames(points, dt=.21)
    s = Stream(trace, 22.)
    hit = s.wait(False)
    i = next(i for i,(t,_) in enumerate(trace) if t == hit["captured"])
    block = positions[i+1-hit["frames"]:i+1]
    assert len(block) >= 4 and max(abs(x-block[0]) for x in block) <= 10.
    assert max(abs(a-b) for a,b in zip(block,block[1:])) <= .21*25.


@pytest.mark.parametrize("speed,first", [(24.999, 3), (25., 3), (25.01, 6), (80., 6)])
def test_last_frame_speed_resets_dwell_even_within_ten_pixels(speed, first):
    trace = frames([(row(),)]*3 + [(row(960.+speed*.06),)]*5)
    s = Stream(trace)
    assert s.wait(False)["captured"] == trace[first][0]


def test_min_frames_and_actual_exposure_duration_both_required():
    s = Stream(frames([(row(),)]*10, dt=.05))
    s.p.below_grab.min_still_frames = 7
    hit = s.wait(False)
    assert hit["frames"] == 7 and hit["dwell_s"] == pytest.approx(.30)


def test_stop_is_checked_without_new_exposures():
    s = Stream([], 35.)
    s.cancel = .15
    with pytest.raises(RuntimeError, match="STOP"):
        s.wait()
    assert s.t <= .1751


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("follows,old,skew", [(False, True, 0.), (True, True, 0.), (True, False, 2.1)])
@pytest.mark.parametrize("z", [100., 140.])
@pytest.mark.parametrize("x,r", [(0., 23.), (38., 95.), (61., 116.)])
def test_jaw_projection_versus_world_pinhole(sign, follows, old, skew, z, x, r):
    cam = Camera(sign=sign, follows=follows, skew=skew)
    poses = cam.poses(old=old)
    expected = cam.project(tip(x, r), TABLE+BLOCK, (z, x, r))
    assert jaw_at_pose(poses, x, r, z) == pytest.approx(expected, abs=1e-6)


def guard_rig():
    c = Camera()
    p = c.poses()
    tx, tr, z = 42., 101., 140.
    u, v = c.project(tip(tx, tr), TABLE+BLOCK, (100., 20., 90.))
    jaw = c.project(tip(tx, tr), TABLE+BLOCK, (z, tx, tr))
    assert math.dist(jaw, (u, v)) > 60.
    s = Stream([(.90, frame(.90, row(u, v), stamp=20))])
    s.t = 1.
    arm = NS(poses=p, _position=lambda: dict(x=tx, r=tr, z=z))
    hit = dict(u=u, v=v, captured=.90, stamp_ns=20)
    releases = []
    check = DescentCheck(arm, hit, 1, s.read, s.check, s.now, s.sleep, lambda: releases.append(s.t))
    return NS(**locals())


@pytest.mark.parametrize("why", ["lost", "drift", "clock", "ros", "stale", "invalid"])
def test_before_xr_requires_visible_same_target(why):
    h = guard_rig()
    h.s.samples = [(0., dict(lost=frame(1., stamp=21),
                    drift=frame(1., row(h.u+14.01, h.v), stamp=21),
                    clock=frame(.89, row(h.u, h.v), stamp=21),
                    ros=frame(1., row(h.u,h.v), stamp=19),
                    stale=frame(.63, row(h.u,h.v), stamp=21),
                    invalid=frame(1., row(math.nan), stamp=21))[why])]
    with pytest.raises(TurntableMovedAbort, match="before_xr"):
        h.check.before_move()
    assert not h.releases


@pytest.mark.parametrize("after", ["jaw", "edge", "other_visible", "zero_detected", "nearest"])
def test_after_xr_accepts_true_jaw_and_fresh_occlusion(after):
    h = guard_rig()
    h.s.samples.append((1., frame(1., row(h.u+14., h.v), stamp=21)))
    h.check.before_move()
    h.s.t = 2.
    x, y = h.jaw
    seen = dict(jaw=[row(x,y)], edge=[row(x+27.999999,y)], other_visible=[row(color=4)],
                zero_detected=[], nearest=[row(h.u,h.v), row(x,y)])[after]
    h.s.samples.append((2., frame(1.85, *seen, stamp=22)))
    h.check(h.tx, h.tr)
    assert h.releases == [2.]
    assert (h.check.verdict == "occluded") == (after in ("other_visible", "zero_detected"))
    with pytest.raises(RuntimeError, match="顺序"):
        h.check(h.tx,h.tr)


@pytest.mark.parametrize("bad", ["moved", "old_uv", "unavailable", "stale", "too_early",
                                 "future", "same_ros", "no_stamp", "nan", "missing_stamp"])
def test_after_xr_never_confuses_old_or_malformed_images_with_occlusion(bad):
    h = guard_rig()
    h.check.before_move()
    h.s.t = 2.
    images = dict(moved=frame(2., row(h.jaw[0]+28.001,h.jaw[1]), stamp=22),
                  old_uv=frame(2., row(h.u,h.v), stamp=22), unavailable=[],
                  stale=frame(1.65, stamp=22), too_early=frame(1.849, stamp=22),
                  future=frame(3., stamp=22), same_ros=frame(2., stamp=20),
                  no_stamp=frame(2.), nan=frame(2., row(math.nan), stamp=22),
                  missing_stamp=[row()])
    h.s.samples.append((2., images[bad]))
    with pytest.raises(TurntableMovedAbort, match="after_xr"):
        h.check(h.tx,h.tr)
    assert not h.releases and h.s.t <= 2.3501
    if bad in ("moved","old_uv"):
        assert h.s.t == 2.


def test_stop_during_exposure_wait():
    h = guard_rig()
    h.check.before_move()
    h.s.cancel = 1.045
    with pytest.raises(RuntimeError, match="STOP"):
        h.check(h.tx,h.tr)
    assert not h.releases and h.s.t <= 1.06


@pytest.mark.parametrize("fps", [5,10,15,25,30])
@pytest.mark.parametrize("quiet_tail", [False, True])
def test_hough_jitter_then_calm_is_not_proof_of_a_rotation(fps, quiet_tail):
    for seed in range(1303,1335):
        rng = random.Random(seed)
        points = [(row(960+rng.uniform(-7,7),540+rng.uniform(-7,7)),) for _ in range(5*fps)]
        if quiet_tail:
            points += [(row(),)]*fps
        s = Stream(frames(points,dt=1/fps), 6.15)
        with pytest.raises(RuntimeError, match="超时"):
            s.wait()


@pytest.mark.parametrize("color", [1,3])
@pytest.mark.parametrize("delta", [2.5, 3.5, 5., 8.])
def test_two_consecutive_fast_steps_even_below_noise_diameter(color, delta):
    trace = []
    for i in range(9):
        point = row(960.+min(2,i)*delta,540.,color)
        trace.append((point,) if color==1 else (row(),point))
    s = Stream(frames(trace,dt=.05))
    hit = s.wait()
    assert hit["motion_reason"] == ("target_moved" if color==1 else "disk_moved")
    assert hit["captured"] == pytest.approx(.35)


def test_mission_material_header_empty_duplicate_and_rollback():
    import threading
    import time
    from r1_mission.mission_node import MissionNode
    n = object.__new__(MissionNode)
    n._station_lock = threading.Lock()
    n._vision_materials_stamp = 0
    n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1_300_000_000))
    msg = NS(header=NS(stamp=NS(sec=1, nanosec=200_000_000)), materials=[])
    n._on_vision_materials(msg)
    a = n._read_materials()
    assert a.stamp_ns == 1_200_000_000 and not a and 0 <= time.monotonic()-a.captured < .6
    msg.materials = [NS(color_id=1, color_name="red", center_x=920., center_y=500., area_px=8100., stable=True)]
    for ns in (200_000_000, 199_999_999, 400_000_000):
        msg.header.stamp.nanosec = ns
        n._on_vision_materials(msg)
        b = n._read_materials()
        assert not b and a.stamp_ns == b.stamp_ns and a.captured == b.captured
    msg.header.stamp.nanosec = 250_000_000
    n._on_vision_materials(msg)
    d = n._read_materials()
    assert d[0]["captured"] == d.captured and d[0]["stamp_ns"] == d.stamp_ns
    assert d[0]["center_x"] == 920. and d.captured > a.captured


@pytest.mark.parametrize("bad", ["fast", "off_disk", "missing", "ros_repeat", "future", "origin"])
def test_latest_physical_exposure_pair_can_veto_a_sampled_hit(bad):
    trace = frames([(row(),)]*7)
    image = trace[3][1]
    image.stamp_ns = 90
    # The scheduled samples .17 and .23 both look still. The camera
    # actually captured an intervening exposure at .21.
    image.previous = dict(fast=frame(.21,row(961.),stamp=89),
                          off_disk=frame(.21,row(v=215.),stamp=89),
                          missing=frame(.21,stamp=89), ros_repeat=frame(.21,row(),stamp=90),
                          future=frame(.24,row(),stamp=89),
                          origin=frame(.04,row(),stamp=89))[bad]
    for i in range(4,7):
        trace[i][1].stamp_ns = 90+i
        trace[i][1].previous = frame(trace[i][0]-.02,row(),stamp=89+i)
    s = Stream(trace)
    hit = s.wait(False)
    assert hit["captured"] == pytest.approx(.41) and hit["frames"] == 4


@pytest.mark.parametrize("bad", [{"count":1},{"error":"capture failed"},{"detected":True}])
def test_camera_error_cannot_claim_empty_detection(bad):
    from r1_mission.below_grab import valid_material_report
    assert not valid_material_report(NS(materials=[], **bad))
    assert valid_material_report(NS(materials=[], error="", detected=False, count=0))


def test_camera_predecessor_has_constant_depth():
    from r1_mission.mission_node import MissionNode
    import threading
    n = object.__new__(MissionNode)
    n._station_lock = threading.Lock()
    n._vision_materials_stamp = 0
    n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1_300_000_000))
    msg = NS(header=NS(stamp=NS(sec=1,nanosec=0)), materials=[])
    for i in range(1,101):
        msg.header.stamp.nanosec = i*1_000_000
        n._on_vision_materials(msg)
    last = n._read_materials()
    assert last.stamp_ns == 1_100_000_000 and last.previous.stamp_ns == 1_099_000_000
    assert last.previous.previous is None
    msg.error = "camera fault"
    msg.header.stamp.nanosec += 1
    n._on_vision_materials(msg)
    assert n._read_materials() == [] and not isinstance(n._read_materials(), MaterialFrame)


def test_noisy_old_pause_does_not_hide_late_short_real_advance():
    points = [(row(960.+(-1)**i*5.),) for i in range(22)]
    points += [(row(),)]*12 + [(row(963.),)] + [(row(966.),)]*8
    s = Stream(frames(points,dt=.05),3.)
    hit=s.wait()
    assert hit["motion_reason"] == "target_moved" and hit["u"] == 966.
    assert 1.98 <= hit["captured"] <= 2.05


def test_displacement_anchor_survives_long_slow_forward_progress():
    points = [(row(930.+min(i,26)),) for i in range(40)]
    s = Stream(frames(points,dt=.08),4.)
    hit=s.wait()
    assert hit["motion_reason"] == "target_moved" and hit["captured"] > 2.

@pytest.mark.parametrize("fps,seed", [(5,1305),(10,1307),(15,1318),(25,1311),(30,1317)])
@pytest.mark.parametrize("turn", [False,True])
def test_original_vision_tracker_old_pause_and_new_stop(fps, seed, turn):
    """Use the real frozen tracker, including two previously deceptive traces."""
    from bisect import bisect_right
    from r1_vision.vision_node import _Tracker
    tracker = _Tracker()
    rng = random.Random(seed)
    rows, times = [], []
    for i in range(fps*35):
        t = round(.05+i/fps, 8)
        angle = 2*math.pi*rng.random()
        noise = rng.uniform(0., 7.)*complex(math.cos(angle), math.sin(angle))
        x = 960.+(max(-90., min(0., (t-5.55)*180.)) if turn else 0.)
        h = NS(color_id=1, center_x=x+noise.real, center_y=540.+noise.imag, radius=80.)
        tracker.update([h], now=t)
        exposure = frame(t, row(h.center_x,h.center_y), stamp=i+1)
        if rows:
            exposure.previous = MaterialFrame(rows[-1], times[-1], i)
        rows.append(exposure)
        times.append(t)
    s = Stream([],35.)
    def latest():
        n = bisect_right(times, s.now())
        return rows[n-1] if n else []
    s.read = latest
    if not turn:
        with pytest.raises(RuntimeError, match="超时"):
            s.wait()
    else:
        hit = s.wait()
        assert hit["motion_reason"] == "target_moved" and hit["captured"] >= 5.55
        assert hit["dwell_s"] >= .18-1e-9 and hit["frames"] >= 4


@pytest.mark.parametrize("color", [1,4])
def test_nearly_orthogonal_detector_steps_never_arm_old_stop(color):
    sequence = [(960., 540.)]*10 + [(963.,540.)] + [(963.5,543.)]*12
    shots = []
    for u,v in sequence:
        h = row(u,v,color)
        shots.append((h,) if color == 1 else (row(),h))
    with pytest.raises(RuntimeError, match="超时"):
        Stream(frames(shots,dt=.05)).wait()

@pytest.mark.parametrize("delta", [10.,11.,12.])
def test_fast_disk_track_can_leave_before_target_dwell(delta):
    # Below the strict >24 px anchor rule. Only the two ordered fast steps
    # of a different colour qualify, and that track leaves the field of view.
    shots = [(row(), row(760.+i*delta, 250., 3)) for i in range(3)] + [(row(),)]*6
    hit = Stream(frames(shots)).wait()
    assert hit["motion_reason"] == "disk_moved" and hit["frames"] == 4
    assert hit["captured"] == pytest.approx(.35)
