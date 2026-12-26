"""Measured OPS trace replay through the production controller, sampler and solvers."""
import math
from dataclasses import replace
import pytest

from r1_mission.station_nudge import body_target, displacement, MotionError, safe_target
from r1_mission.station_calibration import CalibrationError
from r1_mission.look_and_move import _median_frame
from test_station_closed_loop import Rig


class Replay(Rig):
    """Drive with recorded-style sensor traces, independent of commanded velocities."""
    def __init__(self, root, stage, twist=2.3, overshoot=14.):
        super().__init__(root, stage)
        self.twist, self.overshoot = twist, overshoot
        self.frame_index = 0
        self.leg = ""
        self.peaks, self.deltas, self.returns = [], [], 0
        self.zero_px = (0., 0., 0.)
        self.active = False
        self.table = self.layer == "turntable"
        self.px = .276 if self.table else .4
        if self.table:
            self.store.reference(self.layer, self.session.view, ((960., 540.),), radius=543.)
        go = self.session.align.go

        def feed(target, label, **kw):
            assert kw["calibration"] is True and kw["exact"]
            self.leg, self.start, self.t0 = label, self.true, self.time
            self.frame_index = 0
            self.active = True
            self.end = {"微动 X": (28.2, 1.6, .35), "微动 Y": (1.6, 28.2, .35),
                        "微动 Yaw": (.6, -.8, 3.7)}.get(label)
            if self.end is None:
                self.returns += 1
                # Real nonzero return error and optical residual. The next
                # sample has a different pixel and body origin on each axis.
                home = body_target(self.nominal, (-1)**self.returns*1.8, .48, .19)
                self.end = displacement(self.start, home)
            out = go(target, label, **kw)
            if label.startswith("微动 "):
                self.deltas.append(displacement(self.start, out))
            else:
                self.zero_px = self.origin()
            self.active = False
            return out

        self.session.align.go = feed

    def origin(self):
        return ((11. if self.table else 5.)*(-1)**self.returns, 0., .31*(-1)**self.returns)

    def command(self, item, values):
        self.vel_out = values
        self.commands.append((self.time, values))

    def advance(self, duration):
        finish = self.time+duration
        while self.time < finish-1e-10:
            self.time += min(.0025, finish-self.time)
            if self.active:
                sec = self.time-self.t0
                peak = (0., 30.+self.overshoot, self.twist)
                if self.leg == "微动 Y" and sec < .75:
                    vec = tuple(x*min(1., sec/.65) for x in peak)
                    self.peaks.append(vec)
                elif self.leg == "微动 Y":
                    vec = tuple(x+(y-x)*min(1., (sec-.75)/.40) for x,y in zip(peak, self.end))
                else:
                    vec = tuple(x*min(1., sec/.65) for x in self.end)
                self.true = body_target(self.start, *vec)
            if self.time+1e-8 >= self.next_ops:
                self.update_odom()
            if self.time+1e-8 >= self.next_frame:
                self.captured = self.camera()
                self.next_frame += .04

    def camera(self):
        x, y, a = self.zero_px
        if self.leg.startswith("微动 "):
            dx, dy, yaw = displacement(self.start, self.true)
            x, y, a = x-dx/self.px, y+dy/self.px, a+yaw
        elif self.leg:
            x, y, a = self.origin()
        j = (-3., 2., 3., -2., 0.)[self.frame_index % 5]
        self.frame_index += 1
        angle = math.radians(a)
        pts = tuple((960+x+j+d*math.cos(angle), 540+y+d*math.sin(angle))
                    for d in ((0.,) if self.table else (-375., 0., 375.)))
        return dict(layer=self.layer, detected=True, stable=True, partial=False, centres=pts,
                    stamp_ns=round(self.time*1e9), captured=self.time, radius_px=543.+j)


@pytest.mark.parametrize("stage", ["RAW_PICK_1", "ROUGH_1", "STORAGE_2"])
def test_real_controller_each_axis_has_own_origin(tmp_path, stage):
    r = Replay(tmp_path, stage)
    r.session.calibrate("micro")
    result = r.store.load(r.layer, r.session.view)
    assert max(y for _,y,_ in r.peaks) == 44.
    assert max(a for _,_,a in r.peaks) == 2.3
    assert r.deltas[0] == pytest.approx((28.2, 1.6, .35))
    assert r.deltas[1] == pytest.approx((1.6, 28.2, .35))
    expected = ((.276, 0.), (0., -.276)) if r.table else ((1.,0.,0.),(0.,1.,0.),(0.,0.,-1.))
    error = max(abs(x-y) for row, target in zip(result.matrix, expected)
                for x, y in zip(row, target))/(.276 if r.table else 1.)
    print(stage, "measured", r.deltas, "max coefficient error", error, "matrix", result.matrix)
    assert error < .01
    assert r.drive.minimum_clearance >= .004 and not any(r.vel_out)
    if r.table:
        pixels = [e["pixels"][0] for e in r.trace if e["type"] == "capture"]
        assert math.dist(pixels[2], pixels[0]) == pytest.approx(11.)
        assert result.radius == 543.


@pytest.mark.parametrize("angle,extra", [(5., 14.), (2., 26.)])
def test_deviation_diagnostic_and_no_return_after_motor_fault(tmp_path, angle, extra):
    r = Replay(tmp_path, "ROUGH_1", angle, extra)
    before = r.store.paths[r.layer].read_bytes()
    with pytest.raises(MotionError, match="工位移动大幅偏离目标") as error:
        r.session.calibrate("micro")
    print(error.value)
    for key in ("moved=(", "dist_mm=", "dist_limit_mm=55.000", "dyaw_deg=",
                "yaw_limit_deg=3.800", "gain="):
        assert key in str(error.value)
    assert r.returns == 1 and r.store.paths[r.layer].read_bytes() == before and not any(r.vel_out)


@pytest.mark.parametrize("pause,ok", [(.150, True), (.220, True), (.221, False)])
def test_scheduler_jitter(tmp_path, pause, ok):
    r = Rig(tmp_path)
    r.drive.wait()
    target = body_target(r.true, 30.)
    delayed = []
    def late(dt):
        if not delayed and r.commands:
            delayed.append(r.time)
            dt = pause
        r.advance(dt)
    r.drive.sleep = late
    if ok:
        end = r.drive.move(target, calibration=True)
        assert math.hypot(*displacement(end, target)[:2]) <= 2.5
    else:
        with pytest.raises(MotionError, match="调度中断"):
            r.drive.move(target, calibration=True)
    assert delayed and not any(r.vel_out)


@pytest.mark.parametrize("calibration", [False, True])
def test_logged_residual_and_hard_stop(tmp_path, calibration):
    r = Rig(tmp_path)
    r.drive.wait()
    target = body_target(r.true, .465, -.498, -.100)
    result = r.drive.move(target, calibration=calibration)
    dx, dy, yaw = displacement(result, target)
    if calibration:
        assert math.hypot(dx, dy) > .65 and not any(any(v) for _, v in r.commands)
    else:
        assert math.hypot(dx, dy) <= 2. and abs(yaw) <= .35
        assert not any(any(v) for _, v in r.commands)
    r.field.clearance = lambda pose: .0039
    with pytest.raises(MotionError, match="净空"):
        safe_target(r.field, r.true, target, exact=True)
    with pytest.raises(MotionError, match="净空"):
        r.drive.move(target, calibration=calibration)
    assert not any(r.vel_out)


@pytest.mark.parametrize("layer,limit", [("rings",3.5), ("stacking",3.5), ("turntable",4.5),
                                          ("rings",5.5), ("stacking",5.5), ("turntable",6.)])
def test_worst_is_removed_instead_of_oldest(layer, limit):
    frames = [(((x, 0.),), 543., i) for i, x in enumerate((0., -limit, 19., 0., limit))]
    assert _median_frame(frames, False, layer) is None
    assert [item[2] for item in frames] == [0,1,3,4]
    frames.append((((0., 0.),), 543., 5))
    assert _median_frame(frames, False, layer).points == ((0., 0.),)


def test_slow_first_frame_then_recoil_restarts_window(tmp_path):
    r = Rig(tmp_path, "RAW_PICK_1")
    r.drive.wait()
    start = r.time
    r.next_frame = start+.94
    read = r.drive._read
    def recoil():
        item = read()
        if r.time-start >= 1.02:
            item.pose = body_target(item.pose, 2.8, yaw_deg=.49)
        if 1.02 <= r.time-start < 1.042:
            item.velocity = (.018,0.,0.)
        return item
    r.drive._read = recoil
    result = r.session._capture()
    assert min(result.stamps)/1e9 > start+1.15


def test_bad_disk_radius_returns_without_commit(tmp_path):
    r = Replay(tmp_path, "RAW_PICK_1")
    acquire = r.session._capture
    def invalid():
        obs = acquire()
        return replace(obs, radius=620.) if r.leg == "微动 X" else obs
    r.session._capture = invalid
    before = r.store.paths[r.layer].read_bytes()
    with pytest.raises(CalibrationError, match="已回原位.*12%"):
        r.session.calibrate("micro")
    assert r.returns == 1 and r.store.paths[r.layer].read_bytes() == before


def test_preflight_obstacle_before_enable(tmp_path):
    r = Rig(tmp_path)
    before = r.store.paths[r.layer].read_bytes()
    r.session.enable = lambda: pytest.fail("must not enable")
    real = r.field.clearance
    r.field.clearance = lambda pose: .003 if displacement(r.nominal, pose)[1] > 20. else real(pose)
    with pytest.raises(MotionError, match="微动 Y 移动前检查失败.*净空"):
        r.session.calibrate("micro")
    assert not any(r.vel_out) and r.store.paths[r.layer].read_bytes() == before


@pytest.mark.parametrize("stage,limit", [("RAW_PICK_1", 10.), ("ROUGH_1", 8.), ("STORAGE_2", 8.)])
def test_origin_boundary_is_inclusive(tmp_path, stage, limit):
    r = Replay(tmp_path, stage)
    r.zero_px = (limit, 0., 0.)
    r.session.calibrate("micro")
    assert r.store.read(r.layer)["micro_calibration"]["complete"]


@pytest.mark.parametrize("speed,angle,ok", [
    (44.,2.,True), (44.2,1.9,False), (34.,2.1,False),
    (44.2,1.9,True), (34.,2.1,True), (55.2,1.9,False), (34.,3.6,False),
])
def test_formal_deviation_window_and_precision(tmp_path, speed, angle, ok):
    r = Replay(tmp_path, "ROUGH_1", angle, speed-30.)
    # A precision finish retains the original window. Exercise both modes at the same inputs.
    r.drive.precision_finish = (speed, angle, ok) in {
        (44., 2., True), (44.2, 1.9, False), (34., 2.1, False),
    }
    r.set_arm("rings")
    r.drive.wait()
    r.leg, r.start, r.t0, r.active = "微动 Y", r.true, r.time, True
    r.end = (.3, 29.6, .14)
    target = body_target(r.true, left_mm=30.)
    if ok:
        result = r.drive.move(target)
        x, y, yaw = displacement(result, target)
        assert math.hypot(x,y) <= .65 and abs(yaw) <= .15
    else:
        window = ("dist_limit_mm=44.000.*yaw_limit_deg=2.000" if r.drive.precision_finish
                  else "dist_limit_mm=55.000.*yaw_limit_deg=3.500")
        with pytest.raises(MotionError, match=window):
            r.drive.move(target)
    assert not any(r.vel_out)


def test_rebuild_on_outlier_and_old_exposure_never_votes(tmp_path):
    r = Rig(tmp_path, "RAW_PICK_1")
    r.drive.wait()
    t0 = r.time
    records = {}
    def frame(layer):
        o = r.captured
        records[o["stamp_ns"]] = len(records) if o["stamp_ns"] not in records else records[o["stamp_ns"]]
        if records[o["stamp_ns"]] == 3:
            return dict(o,centres=((1700.,550.),))
        return o
    r.session.align._frame = frame
    result = r.session._capture()
    assert len(result.stamps) == 5 and 3 not in [records[stamp] for stamp in result.stamps]
    assert min(result.stamps)/1e9 > t0
