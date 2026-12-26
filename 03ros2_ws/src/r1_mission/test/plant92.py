"""Deterministic ROS-free axis, servo, fault and virtual-time model for Layer 92."""
import math
from dataclasses import dataclass

from r1_mission.arm_executor import ArmWorkcellExecutor
from r1_mission.speed_accuracy import R512


@dataclass
class Stroke:
    start: float
    base: float
    goal: float
    speed: float
    accel: float
    freeze: float = None

    def at(self, clock):
        if self.freeze is not None:
            return self.freeze, True
        d = abs(self.goal-self.base)
        if d == 0:
            return self.goal, False
        ramp = min(math.sqrt(d/self.accel), self.speed/self.accel)
        total = ramp+d/(self.accel*ramp)
        dt = max(0., clock-self.start)
        if dt >= total:
            return self.goal, False
        if dt < ramp:
            travel = .5*self.accel*dt**2
        elif dt > total-ramp:
            travel = d-.5*self.accel*(total-dt)**2
        else:
            travel = self.accel*ramp*(dt-.5*ramp)
        return round(self.base+math.copysign(travel, self.goal-self.base), 2), True


class Plant:
    def __init__(self, poses=None, start=(132.,20.,90.), *, hz=50., grip_s=.12, ack=.004):
        if poses is None:
            from test_turntable_3d import Camera
            poses = Camera().poses()
            poses.limits["z"]["safe"] = 100.
            poses.limits["r"].update(min_limit=-110., max_limit=220.)
            poses.auto_safe_z = 132.
            tray = poses.tray_turntable.load_pose
            tray.x, tray.r, tray.safe_z, tray.work_z = 20.,198.,132.,109.
            poses.work_z["tray_work_z"] = 109.
        self.p = poses
        for k, (v,a) in R512.items():
            setattr(self.p,k+"_speed",v)
            setattr(self.p,k+"_accel",a)
        self.p.arm_fast_profile = True
        self.t, self.ack, self.hz, self.grip_s = 5., ack, hz, grip_s
        self.axes = [Stroke(0., p, p, 1.,1.) for p in start]
        self.log = []
        self.stall, self.inject = {}, lambda s:None
        self.stop_reason = ""
        self.open, self.closed = self.p.fallback_open_pos, self.p.fallback_close_pos
        self.servo = (0., self.open, self.open)
        self.arm = ArmWorkcellExecutor(self.p, self.send, self.read, self.grip,
                                       sleep_fn=self.sleep, now_fn=self.now,
                                       stop_requested=lambda:self.stop_reason)
        self.arm.require_live_gripper = True

    def now(self):
        return self.t

    def sleep(self,seconds):
        assert seconds >= 0.
        self.t += seconds

    def sample(self):
        return min(self.t,math.floor(self.t*self.hz)/self.hz)

    def read(self):
        t = self.sample()
        data = {}
        for i, stroke in enumerate(self.axes):
            pos, moving = stroke.at(t)
            data[str(i)] = dict(pos=pos, target=stroke.goal, moving=moving, motor_ok=True, homed=True,
                                state_name="MOVING" if moving else "READY", fault=0,
                                arrived=not moving, rx_mono=t)
        self.inject(data)
        return data

    def grip(self):
        start, before, after = self.servo
        ts = self.sample()
        f = max(0.,min(1.,(ts-start)/self.grip_s))
        moving = f < 1.
        return dict(online=True, valid=True, err=0, moving=moving, speed=100 if moving else 0,
                    pos=round(before+f*(after-before)), rx_mono=ts, age_ms=0), dict(
                        active=False, captured_mask=7, open_raw=self.open, closed_raw=self.closed)

    def send(self, op, axis, value, speed, accel):
        raw = self.read()
        actual = [s.at(self.t)[0] for s in self.axes]
        self.log.append(dict(t=self.t, op=op, axis=axis, value=value, live=actual,
                             z=raw["0"]["pos"], up=raw["0"]["moving"],
                             xr_still=all(not raw[k]["moving"] for k in "12")))
        if op == 2:
            goal = value/100.
            self.axes[axis] = Stroke(self.t,actual[axis],goal,speed/10.,accel,self.stall.pop(axis,None))
        elif op == 3:
            self.axes[axis] = Stroke(self.t,actual[axis],actual[axis],1.,1.)
        elif op in (9,20):
            self.servo = (self.t,self.grip()[0]["pos"],(self.open if axis==2 else self.closed)
                          if op==20 else value)
        else:
            assert op == 28
        self.sleep(self.ack)
        return True,""

    def moves(self, axis=None, op=2):
        return [row for row in self.log if row["op"] == op and (axis is None or row["axis"]==axis)]
