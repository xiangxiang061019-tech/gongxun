"""Exercise the live map and station callbacks, with a virtual 50 Hz OPS clock."""
import math
from types import SimpleNamespace as NS
import time

import pytest

from r1_mission import field_layout as fl, mission_drive as md, mission_node as mn
from r1_mission.station_nudge import MotionError
from test_bench_health import setup_station, run
from test_station_closed_loop import Rig


def test_live_cache_invalidation_and_failed_refresh(monkeypatch):
    d = object.__new__(md.MissionDrive)
    d.frame, d.half_extents, d.layout = "map", (.145, .14), fl.default_layout()
    info = NS(size_x=540, size_y=540, resolution=.005, layer="global", update_time=0,
              map_load_time=NS(sec=7, nanosec=1),
              origin=NS(position=NS(x=-.15, y=-.15), orientation=NS(x=0, y=0, z=0, w=1)))
    cells = bytearray(540**2)
    server = NS(header=NS(frame_id="map", stamp=0), metadata=info, data=cells)
    calls, builds = [], []
    real = fl.dynamic_field

    def build(*a, **kw):
        builds.append(1)
        return real(*a, **kw)

    def request(r):
        calls.append(r)
        return NS(result=lambda:NS(map=server))

    monkeypatch.setattr(fl, "dynamic_field", build)
    monkeypatch.setattr(md, "GetCostmap", NS(Request=NS))
    d.costmap = NS(wait_for_service=lambda **kw:True, call_async=request)
    d._wait = lambda *a, **kw:True
    t0 = time.perf_counter()
    a = d.snapshot()
    t1 = time.perf_counter()
    for j in range(20):
        server.header.stamp = info.update_time = j
        d._sweep_cache[42] = 3
        assert d.snapshot() is a and not d._sweep_cache
    print("snapshot ms cold=%.3f cached_mean=%.3f" % ((t1-t0)*1000, (time.perf_counter()-t1)*50))
    assert len(calls) == 21 and len(builds) == 1
    idx = 230*540+270
    def changed():
        nonlocal a
        prev, count = a, len(builds)
        a = d.snapshot()
        assert prev is not a and d.snapshot() is a and len(builds) == count+1
    cells[idx] = 3  # Even a non-lethal change must invalidate.
    changed()
    cells[idx] = 254
    changed()
    assert a.grid[idx] == 254
    d.layout["qr"]["center_x_mm"] = 650
    changed()
    d.half_extents = (.144, .140)
    changed()
    info.map_load_time.nanosec += 1
    changed()
    info.origin.position.x += 1e-8
    changed()
    info.resolution += 1e-9
    changed()
    info.layer = "local"
    changed()
    info.resolution = .01
    with pytest.raises(md.DriveError):
        d.snapshot()
    assert d.field is None
    info.resolution = .005
    d.snapshot()
    d._wait = lambda *a, **kw:False
    with pytest.raises(md.DriveError, match="timed out"):
        d.snapshot()
    assert d.field is None


@pytest.mark.parametrize("action", ["anchor", "reference"])
@pytest.mark.parametrize("pause", [.150, .180, .220, .368])
def test_snapshot_gap_needs_new_sample(setup_station, action, pause):
    n, rig, _ = setup_station
    stamps = []
    original = n._bench._position

    def stalled():
        rig.advance(pause)  # block mission callbacks, not the simulated board
        stamps.append(rig.time)
        assert rig.time-n._odometry.stamp >= pause-1e-8

    def position(kind, sample):
        assert sample.stamp > stamps[0]
        stamps.append(sample.stamp)
        original(kind, sample)

    n.drive.snapshot = stalled
    n._bench._position = position
    run(n, action)
    assert len(stamps) == 2 and n._bench.anchor and not n.enabled
    assert not n._station_faults and not any(rig.vel_out)
    if action == "reference":
        assert any(e["type"] == "view" for e in rig.trace)
        assert any(e["type"] == "capture" for e in rig.trace)


def test_pose_blocker_before_and_during_read(setup_station):
    n, rig, _ = setup_station
    start = rig.time
    n._execution_pose_blocker = lambda:"pose_valid=False"
    with pytest.raises(MotionError, match="pose_valid=False"):
        n._bench.wait_arm()
    with pytest.raises(MotionError, match="item=None.*pose_valid=False"):
        n._bench.read()
    assert rig.time == start


def test_static_age_active_guard_and_precise_reasons(tmp_path):
    r = Rig(tmp_path)
    d = r.drive
    sample = r.read()
    d._read = lambda:sample
    sample.stamp = r.time-.320
    assert d.sample(static=True) is sample
    with pytest.raises(MotionError, match=r"age=320.0 ms, limit=300 ms"):
        d.sample()
    d._last_active = r.time-.010
    with pytest.raises(MotionError, match="limit=300 ms"):
        d.wait()
    d._last_active = -math.inf
    d._quiet = lambda item:False
    with pytest.raises(MotionError, match="limit=300 ms"):
        d.wait()
    d._quiet = lambda item:True
    sample.stamp = r.time-.401
    with pytest.raises(MotionError, match="age=401.0 ms, limit=400 ms"):
        d.sample(static=True)
    sample.stamp = r.time+.003
    with pytest.raises(MotionError, match="future stamp"):
        d.wait()
    sample.velocity = (math.nan, 0, 0)
    with pytest.raises(MotionError, match="non-finite"):
        d.wait()
    d._read = lambda:None
    d.feedback_detail = lambda:"frame_id='bad'"
    with pytest.raises(MotionError, match="item=None.*frame_id"):
        d.wait()


def test_wait_glitch_and_timeout_and_abort(tmp_path):
    r = Rig(tmp_path)
    r.next_ops = r.time+.38
    r.advance(.28)
    start = r.time
    r.drive.wait()
    assert r.time-start >= .215
    r.next_ops = math.inf
    r.advance(.30)
    with pytest.raises(MotionError, match="age=.*ms, limit=400 ms.*超时"):
        r.drive.wait(.2)
    start = r.time
    r.stop_after = start+.035
    with pytest.raises(MotionError, match="operator stop"):
        r.drive.wait()
    assert r.time-start < .051


def test_static_jitter_does_not_count_duplicates(tmp_path):
    r = Rig(tmp_path)
    d = r.drive
    r.next_ops = math.inf
    first = d.sample(static=True)
    r.advance(.0758)
    assert not d.settled(d.sample(static=True))
    r.update_odom()
    d.sample(static=True)
    assert d._still == first.stamp
    r.advance(.06)
    assert not d.settled(d.sample(static=True))
    r.update_odom()
    assert d.settled(d.sample(static=True))
    r.advance(.13)
    r.update_odom()
    assert not d.settled(d.sample(static=True))


def test_capture_drops_votes_across_ops_gap(tmp_path):
    r = Rig(tmp_path)
    r.drive.wait()
    resume = r.time+.37
    r.next_ops = resume
    result = r.session.align.capture("rings", count=5)
    assert len(set(result.stamps)) == 5 and min(result.stamps)/1e9 > resume+.119


def test_odom_order_frame_and_finite_quality():
    n = object.__new__(mn.MissionNode)
    n.odom_frame, n.base_frame, n.stage = "odom", "base", "IDLE"
    n._last_odom_stamp = None
    n._odometry = None
    stamp = NS(sec=2, nanosec=1)
    p = NS(x=1., y=1.)
    msg = NS(header=NS(frame_id="bad", stamp=stamp), child_frame_id="base",
             pose=NS(pose=NS(position=p, orientation=NS(x=0., y=0., z=0., w=1.))),
             twist=NS(twist=NS(linear=NS(x=0., y=0.), angular=NS(z=0.))))
    n._on_odom(msg)
    assert n._odometry is None and "frame_id" in n._odom_rejection
    msg.header.frame_id = "odom"
    n._on_odom(msg)
    first = n._odometry
    for sec, reason in [(2, "duplicate"), (1, "out-of-order"), (90, "non-finite")]:
        stamp.sec = sec
        p.x = math.nan if sec == 90 else 1.
        n._on_odom(msg)
        assert reason in n._odom_rejection and n._odometry is first
    stamp.sec, p.x = 3, 1.01
    n._on_odom(msg)
    assert n._odometry.pose.x == 1.01 and not n._odom_rejection
    assert len(n._station_samples) == 2


def test_no_commands_on_invalid_pose_at_end_of_snapshot(setup_station):
    n, rig, _ = setup_station
    n._bench.anchor = object()
    def lose_pose():
        n._execution_pose_blocker = lambda:"OPS invalid at snapshot"
    n.drive.snapshot = lose_pose
    start = rig.time
    with pytest.raises(MotionError, match="OPS invalid at snapshot"):
        run(n, "anchor")
    assert rig.time == start and not n.enabled and n._bench.anchor is None


def test_active_sampling_gap_always_stops(tmp_path):
    from r1_mission.station_nudge import body_target
    r = Rig(tmp_path)
    d = r.drive
    d.wait()
    r.next_ops = math.inf
    start = r.time
    with pytest.raises(MotionError, match="age="):
        d.move(body_target(r.true, forward_mm=30))
    assert not any(r.vel_out) and r.time-start <= .301
    assert r.commands and not any(r.commands[-1][1])


def test_odom_jump_during_wait_is_never_retried(tmp_path):
    from r1_mission.station_nudge import body_target
    r = Rig(tmp_path)
    r.drive.sample(static=True)
    r.true = body_target(r.true, forward_mm=40)
    r.advance(.02)
    with pytest.raises(MotionError, match="位姿跳变"):
        r.drive.wait()


def test_static_frame_deadline_not_extended_by_odom_gap(tmp_path):
    r = Rig(tmp_path)
    r.drive.wait()
    start = r.time
    r.next_ops = r.time+.32
    r.session.align._frame = lambda _:None
    with pytest.raises(MotionError, match="1.2 s"):
        r.session.align.capture("rings")
    assert 1.20 <= r.time-start < 1.22
