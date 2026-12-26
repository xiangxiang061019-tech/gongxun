"""Exercise the same station controller through the existing four-wheel response model."""
import math

import pytest

from r1_mission import wheel_model as wheels
from r1_mission.drive_plan import Pose, distance, wrap
from r1_mission.station_nudge import body_target, displacement
from test_station_closed_loop import Rig


class SampledRig(Rig):
    """20 Hz smoother, 20/50 ms wheel clocks, filtered 50 Hz OPS and asynchronous camera."""
    def __init__(self, *args, phase=0., efficiency=(1.,)*4, **kw):
        self.smooth = (0., 0., 0.)
        self.feedback = []
        self.filtered = [0., 0., 0.]
        self.peak = 0.
        self.motor = wheels.WheelModel()
        self.efficiency = efficiency
        self.base = (0.,)*3
        super().__init__(*args, **kw)
        self.smooth_tick = self.time + phase
        self.motion_log = []

    def setup(self):
        super().setup()
        self.drive._smoother = lambda: tuple(self.feedback[-16:])
        self.drive._quiet = lambda item: not any(self.motor.sent) and not any(self.smooth)

    def command(self, _, values):
        self.vel_out = values
        if any(values):
            self.motion_log.append((self.time, values))

    def smooth_step(self):
        output = []
        for target, previous, rise, fall, band in zip(
                self.vel_out, self.smooth, (1.2, .50, 4.), (1.50, .50, 4.50), (.005, .005, .010)):
            dv = (rise if previous*target >= 0. and abs(target)>abs(previous) else fall)*.05
            speed = min(previous+dv, max(previous-dv, target))
            output.append(0. if abs(speed) < band else speed)
        self.smooth = tuple(output)
        self.feedback.append((self.time, self.smooth))
        self.smooth_tick += .05
        # A nominal lag includes the average 20/50 ms lower sample-and-hold.
        v = self.smooth
        wire = (round(v[0], 3), round(v[1]*1.45, 3)/1.45, v[2])
        self.commands.append((self.time+self.delay-.035, wire))

    def advance(self, duration):
        end = self.time+duration
        while self.time < end-1e-9:
            dt = min(.0025, end-self.time)
            if self.time >= self.smooth_tick-1e-8:
                self.smooth_step()
            while self.commands and self.commands[0][0] <= self.time+1e-9:
                _, self.base = self.commands.pop(0)
            actual = self.motor.step(self.time, dt, self.base, self.efficiency)
            self.peak = max(self.peak, *map(abs, actual))
            self.vel = tuple(a*b for a,b in zip(wheels.body(actual), self.gain))
            vx, vy, w = self.vel
            self.true = body_target(self.true, vx*dt*1000., vy*dt*1000., math.degrees(w*dt))
            self.time += dt
            if self.time+1e-8 >= self.next_ops:
                self.update_odom()
            if self.time+1e-8 >= self.next_frame:
                self.captured = self.camera()
                self.next_frame += .04
            if self.time >= self.stop_after:
                self.block = "operator stop"

    def update_odom(self):
        super().update_odom()
        last = self.readings[-1]
        last.pose = Pose(round(self.raw.x, 4), round(self.raw.y, 4),
                         math.radians(round(math.degrees(self.raw.yaw), 2)))
        if len(self.readings) > 1:
            prev = self.readings[-2]
            dx, dy, a = displacement(prev.pose, last.pose)
            dt = self.time-prev.stamp
            for i, v in enumerate((dx*.001/dt, dy*.001/dt, math.radians(a)/dt)):
                self.filtered[i] = .4*v+.6*self.filtered[i]
            last.velocity = tuple(self.filtered)


@pytest.mark.parametrize("start,phase,delay,gain,seed", [
    ((35., -25., 3.5), .045, .20, 2.5, 1),
    ((35., -25., 3.5), .000, .18, 2.5, 1),
    ((35., -25., 3.5), .005, .20, 1.8, 3),
    ((35., -25., 3.5), .015, .15, .9, 9),
    ((35., -25., 3.5), .035, .20, 1.45, 1),
    ((-31., 22., -3.2), .000, .18, 1., 175),
    ((50., 0., 4.), .035, .20, 2.5, 108),
    ((-15., 10., -1.), .035, .20, 2.5, 162),
])
def test_delayed_sampling_and_filtered_ops(tmp_path, start, phase, delay, gain, seed):
    r = SampledRig(tmp_path, seed=seed, offset=start, drift=(8., -6., .55), delay=delay,
                   phase=phase, gain=(.992, gain, 1.01))
    a = r.session.align_station()
    assert a.steps <= 3 and distance(r.true, r.target) < .001
    assert abs(wrap(r.true.yaw-r.target.yaw)) < math.radians(.4)
    assert r.peak < wheels.MAX_RPM and r.min_true_clearance >= .004
    assert len(r.corrector.history) == 1 and r.corrector.history[0].accepted
    assert not any(r.vel_out) and not any(r.motor.sent)


@pytest.mark.parametrize("offset", [-100., -65., -35., 48., 61., 95.])
def test_no_search_gap_between_disk_stops(tmp_path, offset):
    r = SampledRig(tmp_path, "RAW_PICK_2", random_mm=offset,
                   phase=.035, gain=(.992, 1.45, 1.01))
    a = r.session.align_station()
    assert a.steps <= 4 and distance(r.true, r.target) <= .004
    assert not r.corrector.history
    r.session.travel()
    assert distance(r.true, r.nominal) < .008


def test_no_hunting_against_noise(tmp_path):
    r = SampledRig(tmp_path, offset=(.35, -.17, .08))
    assert r.session.align_station().steps == 0
    assert not r.motion_log


@pytest.mark.parametrize("seed,phase,delay,gain", [
    (1,.035,.20,1.45), (1,.035,.15,2.5), (1,.005,.18,2.5),
    (1,.035,.20,2.5), (1,.000,.18,.9), (23,.007,.18,1.45),
])
def test_no_repeated_reversals_after_pivot(tmp_path, seed, phase, delay, gain):
    r = SampledRig(tmp_path, seed=seed, offset=(35.,-25.,3.5), drift=(8.,-6.,.55),
                   delay=delay, phase=phase, gain=(.992,gain,1.01))
    result = r.session.align_station()
    assert result.steps == 2
    for i in range(3):
        commands = [v[i] for _,v in r.motion_log if v[i]]
        assert sum(a*b < 0 for a,b in zip(commands,commands[1:])) <= 1
    xys = [displacement(r.nominal,p) for p in r.trajectory]
    assert max(max(-x,y) for x,y,_ in xys) < 1.2
    assert distance(r.true,r.nominal) < .001


def test_near_straight_step_still_requires_visual_confirmation(tmp_path):
    r = SampledRig(tmp_path, seed=108, offset=(50.,0.,4.), drift=(8.,-6.,.55),
                   delay=.20, phase=.035, gain=(.992,2.5,1.01))
    result = r.session.align_station()
    assert result.steps==2 and result.aligned
    assert [e["type"] for e in r.trace if e["type"] in ("move","capture","update")] == [
        "capture","move","capture","move","capture","update"]
    assert not any(v[1] for _,v in r.motion_log)
    assert distance(r.true,r.nominal) < .001

@pytest.mark.parametrize("phase", [0., .005, .015, .025, .035, .045])
@pytest.mark.parametrize("gain", [.90, 1., 1.45, 1.8, 2.5])
@pytest.mark.parametrize("diameter", [80,75])
def test_two_steps_station_time_budget(tmp_path, phase, gain, diameter, monkeypatch):
    # Keep the full archived 80 mm rig and its 2.50 s deadline. At 75 mm
    # allow up to two 50 ms group periods for quantized fine correction.
    if diameter==80:
        monkeypatch.setattr(wheels,"PER_RPM",math.tau*.040/60.)
    else:
        assert wheels.PER_RPM==pytest.approx(math.tau*.0375/60.)
    # Includes the initial image and both static rechecks. The dedicated
    # actuator gate starts the clock after the view pose has settled.
    r = SampledRig(tmp_path, offset=(35., -25., 3.5), drift=(8., -6., .55),
                   phase=phase, delay=.2, gain=(.992, gain, 1.01))
    result = r.session.align_station()
    assert result.steps <= 2
    assert next(e["seconds"] for e in r.trace if e["type"] == "aligned") <= (2.5 if diameter==80 else 2.6)
    assert distance(r.true, r.target) < .001
    assert abs(wrap(r.true.yaw-r.target.yaw)) < math.radians(.4)
    assert r.corrector.history[-1].accepted
    for i in range(3):
        v = [v[i] for _, v in r.motion_log if v[i]]
        assert sum(a*b < 0. for a, b in zip(v, v[1:])) <= 1


@pytest.mark.parametrize("stage,delta,following", [
    ("QR_SCAN", 90., "RAW_PICK_1"), ("RAW_PICK_1", -95., "ROUGH_1"),
    ("RAW_PICK_1", 95., "ROUGH_1"), ("RAW_PICK_2", -95., "ROUGH_2")])
@pytest.mark.parametrize("drift", [(3., -2., .30), (8., -6., .55), (-8., 6., -.55)])
def test_random_sites_preserve_global_drift_and_upload(tmp_path, monkeypatch, stage, delta,
                                                       following, drift):
    from test_station_closed_loop import _node, check_upload
    from r1_mission.ops_calibration import RigidTransform2D

    r = SampledRig(tmp_path, stage, random_mm=delta, drift=drift,
                   phase=.035, delay=.2, gain=(.992,1.45,1.01))
    n = _node(r,monkeypatch)
    if stage == "QR_SCAN":
        assert r.session.scan(lambda:None, r.code, 13.)
    else:
        outcome = r.session.align_station()
        assert outcome.aligned and distance(r.true, r.target) < .004
        assert abs(wrap(r.read().pose.yaw-r.nominal.yaw)) <= math.radians(.8)
        r.session.travel()
    assert not r.corrector.history
    assert check_upload(r, n, following) == RigidTransform2D()
    # Re-enter the F429 start window in the *unchanged OPS frame*. Physical
    # position error may still contain the imposed drift until a fixed site.
    assert distance(r.read().pose, r.nominal) < .008
    assert abs(distance(r.true, r.nominal)*1000.-math.hypot(*drift[:2])) <= 2.
    assert r.min_true_clearance >= .004 and not any(r.motor.sent)
