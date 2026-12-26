"""Time on the actual actuator path. No ROS or serial I/O."""
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, AxisPose, OP_TRAY_SERVO
from r1_mission.below_grab import MaterialFrame, TurntableMovedAbort
from r1_mission.station_ops import StationOpsRunner
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import StationAlignConfig
from test_arm_gripper import TrayBench
from test_turntable_3d import Camera, TABLE, BLOCK, tip


@pytest.mark.parametrize("action", ["test_pick", "test_place", "go_work", "go_safe"])
@pytest.mark.parametrize("xr", [0., .04, .25, .549, .55, .71, 1.01])
def test_overlapped_tray_ack_to_descent(action, xr):
    bench = TrayBench(None)
    arm = bench.arm
    tt = arm.poses.tray_turntable
    tt.settle_s = .55
    events = []
    def send(*args):
        result = bench.send(*args)
        if args[0] == OP_TRAY_SERVO:
            bench.advance(.03)
            events.append(("ack", bench.time))
        return result

    def move(*args):
        events.append(("xr", bench.time))
        bench.advance(xr)
        events.append(("end", bench.time))

    arm._send_arm_cmd, arm.move_xr = send, move
    arm.tray_action(1, action)
    assert [a for a,_ in events] == ["ack","xr","end"]
    ack, start, end = (t for _,t in events)
    assert ack == start
    cmd = [c for c in bench.calls if c[0] == OP_TRAY_SERVO]
    assert len(cmd) == 1 and cmd[0][:4] == (28, 2, 2048, 1500)
    if action == "test_pick":
        assert bench.calls[0][:2] == (20, 2)
    lower = [t for op, axis, target, _, t in bench.calls if (op,axis,target) == (2,0,1900)]
    assert len(lower) == (0 if action == "go_safe" else 1)
    ready = lower[0] if lower else bench.time
    assert ready >= ack+tt.settle_s and ready >= end
    assert ready-ack == pytest.approx(max(tt.settle_s, xr), abs=.00011)
    assert tt.settle_s + xr - (ready-ack) == pytest.approx(min(tt.settle_s, xr), abs=.00011)


@pytest.mark.parametrize("slot", [None, 0, 1, 2])
def test_manual_tray_waits_full_interval(slot):
    b = TrayBench(None)
    b.arm.poses.tray_turntable.settle_s = .55
    if slot is None:
        b.arm.rotate_tray(1500)
    else:
        b.arm.rotate_tray_to_slot(slot)
    assert len(b.calls) == 1 and b.calls[0][0] == 28
    assert b.time >= b.calls[0][-1]+.55


@pytest.mark.parametrize("fault", ["cancel","feedback","servo","xr","guard"])
def test_no_work_z_on_tray_fault(fault):
    b = TrayBench(None)
    b.arm.poses.tray_turntable.settle_s = .55
    if fault == "cancel":
        b.arm._stop_requested = lambda: b.time > 10.10
    if fault == "feedback":
        b.arm._read_arm_state = lambda: b.read_axes() if b.time < 10.12 else {}
    if fault == "servo":
        b.arm._send_arm_cmd = lambda *args: (False,"tray rejected")
    if fault == "xr":
        def fail(*args):
            raise RuntimeError("XR fault")
        b.arm.move_xr = fail
    if fault == "guard":
        def drop(*args):
            b.axes["0"]["pos"] = 45.
        b.arm.move_xr = drop
    with pytest.raises(RuntimeError):
        b.arm.tray_action(2, "test_place")
    assert b.time < 10.55 and not any(c[:3] == (2, 0, 1900) for c in b.calls)


class Match:
    """The wrist-camera pose and the observed world part are independent."""
    def __init__(self, outcomes, batch=1):
        self.batch = getattr(parse_task_code("156+123+516+231"), f"batch{batch}")
        self.clock, self.started, self.lease = 10., None, False
        self.modes, self.commands, self.messages, self.counts, self.returns = [], [], [], [], []
        self.outcomes, self.attempt, self.stopped = outcomes, -1, False
        self.camera = Camera()
        p = self.camera.poses()
        p.turntable_phase_tracking = False  # replay L91 mode transitions verbatim
        p.travel = AxisPose(140., 0., 0.)
        p.below_grab.wait_timeout_s = .15
        self.axes = [100., 20., 90.]
        self.part = tip(42., 98.)
        self.arm = ArmWorkcellExecutor(p, self.send, self.axes_now, lambda: ({}, {"captured_mask":7}),
                                       sleep_fn=self.sleep, now_fn=self.now,
                                       stop_requested=lambda:self.stopped)
        self.departures = []
        def travel():
            self.departures.append(list(self.axes))
            self.arm.move_to_travel()
        session = NS(align_station=lambda:NS(aligned=True, radius=405.), travel=travel,
                     locked_circle=(960.,330.,405.), wait_arm=self.wait_arm)
        self.runner = StationOpsRunner(
            set_vision_mode=self.mode, publish_twist=None, read_turntable=None, read_pickup=None,
            read_rings=None, read_materials=self.materials, arm_executor=self.arm,
            report_progress=lambda count,*a:self.counts.append(count), align_cfg=StationAlignConfig(),
            sleep_fn=self.sleep, now_fn=self.now, session_factory=lambda name:session,
            log_fn=self.messages.append, stop_reason=lambda:"STOP" if self.stopped else "")
        pick = self.arm.pick_below_uv_to_tray
        def record(*args, **kw):
            assert self.lease and self.modes[-1] == "material"
            self.returns.append(kw["return_to_view"])
            return pick(*args, **kw)
        self.arm.pick_below_uv_to_tray = record

    def sleep(self, dt):
        self.clock += dt

    def now(self):
        return self.clock

    def wait_arm(self):
        self.lease = True
        self.sleep(.01)

    def axes_now(self):
        return {str(i):dict(pos=v, target=v, homed=True, moving=False,
                            motor_ok=True, state_name="READY", rx_mono=self.now())
                for i,v in enumerate(self.axes)}

    def mode(self, name, reset):
        if name == "material":
            assert reset and self.axes == [100.,20.,90.]
            self.attempt += 1
            self.started, self.lease = self.now(), False
        self.modes.append(name)
        return True,""

    def send(self, op, axis, val, speed, accel):
        self.commands.append((self.attempt, self.modes[-1], op, axis, val))
        if (op,axis,val) == (2,0,4012) or op == 28 or (op,axis) == (20,0):
            assert self.modes[-1] == "idle"
        if op == 2:
            if self.modes[-1] == "material" and axis in (1,2):
                assert self.axes[0] >= 140.
            self.axes[axis] = val/100.
        self.sleep(.05)
        return True, ""

    def materials(self):
        assert self.modes[-1] == "material"
        t = self.now()
        outcome = self.outcomes[self.attempt]
        color = self.batch.colors[self.runner.grab_ok]
        if t-self.started < .15 or (outcome == "lost" and self.lease):
            return MaterialFrame([], t)
        moved = self.axes[1:] != [20.,90.]
        if moved and outcome == "occluded":
            return MaterialFrame([], t)
        if moved and outcome == "stop":
            self.stopped = True
        if moved and outcome == "camera_gap":
            return []
        u, v = self.camera.project(self.part, TABLE+BLOCK, self.axes)
        if moved and outcome == "after":
            u += 86.
        if self.lease and outcome == "before":
            v -= 20.1
        return MaterialFrame([dict(color_id=color, center_x=u, center_y=v, captured=t)], t)

    def run(self):
        self.runner.run_raw_pick(self.batch)


@pytest.mark.parametrize("batch", [1,2])
@pytest.mark.parametrize("fault", ["before","lost","after","camera_gap"])
def test_reject_before_z_then_reacquire_and_skip_only_last_return(batch, fault):
    m = Match([fault, "ok", "occluded", "ok"], batch)
    m.run()
    first = [(op,axis,v) for i,_,op,axis,v in m.commands if i == 0]
    if fault in ("before", "lost"):
        assert not any(op == 2 for op,_,_ in first)
    else:
        assert (2,1,4200) in first and (2,2,9800) in first
        assert (2,1,2000) in first and (2,2,9000) in first
    assert not any((op,axis) == (20,0) or op == 28 or (op == 2 and axis == 0 and v < 10000)
                   for op,axis,v in first)
    assert m.counts == [1,2,3] and m.returns[-3:] == [True,True,False]
    assert m.modes == ["material","idle"]*4 + ["idle"]
    assert any("pre-descent abort" in x and "retry 1/2" in x for x in m.messages)
    assert sum("motion_reason=entered_window wait_s=" in x and "frames=" in x for x in m.messages) == 4
    assert sum("pre-descent=occluded" in x for x in m.messages) == 1
    assert m.departures == [[140.,20.,-85.]] and m.axes == [140.,0.,0.]
    last = [x[2:] for x in m.commands if x[0] == 3]
    assert (2,2,9000) not in last and (2,0,10000) not in last
    assert last.count((2,0,4012)) == last.count((2,0,11500)) == 1


def test_retry_counter_per_item_and_no_double_count():
    m = Match(["before","after","ok"]*3)
    m.run()
    assert m.attempt == 8 and m.counts == [1,2,3]
    assert sum("retry 2/2" in x for x in m.messages) == 3
    assert sum(x[2:] == (2,0,4012) for x in m.commands) == 3


@pytest.mark.parametrize("failure", ["before", "after", "lost", "camera_gap"])
def test_three_aborts_stop_instead_of_a_third_retry(failure):
    m = Match([failure]*3)
    with pytest.raises(RuntimeError, match="重试 2 次") as exc:
        m.run()
    assert isinstance(exc.value.__cause__, TurntableMovedAbort)
    assert m.attempt == 2 and not m.counts and not m.departures
    assert m.modes[-1] == "idle" and not any(x[2:] == (2,0,4012) for x in m.commands)
    assert len([x for x in m.messages if " retry " in x]) == 2


def test_stop_propagates_without_retry_or_further_arm_commands():
    m = Match(["stop"])
    with pytest.raises(RuntimeError, match="STOP"):
        m.run()
    assert not m.counts and m.attempt == 0 and not m.departures
    assert m.modes == ["material","idle"] and m.commands[-1][2:] == (2,2,9800)


def test_callback_errors_cancel_descent_and_cannot_be_relabelled():
    m = Match(["ok"])
    m.mode("material", True)
    m.wait_arm()
    uv = m.camera.project(m.part, TABLE+BLOCK, m.axes)
    def reject(tx, tr):
        assert (tx,tr) == (42.,98.) and m.axes == [140.,42.,98.]
        raise ValueError("guard fault")
    with pytest.raises(ValueError, match="guard fault"):
        m.arm.pick_below_uv_to_tray(*uv, 0, pre_descent_check=reject, return_to_view=True)
    assert m.commands[-1][2:] == (2,2,9800)


@pytest.mark.parametrize("fault", ["low", "stale", "moving", "bus", "home", "ok"])
def test_z_guard_is_live_while_xr_is_still_moving(fault):
    b = TrayBench(None)
    b.arm.poses.tray_turntable.settle_s = .55
    b.arm.poses.tray_turntable.load_pose.x = 30.
    active = []
    def read():
        snapshot = b.read_axes()
        if b.calls and b.calls[-1][:2] == (2,1) and len(active) < 2:
            active.append(b.time)
            snapshot["1"].update(state_name="MOVING",moving=True)
            if len(active) == 2:
                z = snapshot["0"]
                if fault == "low": z.update(pos=88.,target=88.)
                if fault == "stale": z["rx_mono"] -= 1.
                if fault == "moving": z["moving"] = True
                if fault == "bus": z["bus_faulted"] = True
                if fault == "home": z["home_active"] = True
        return snapshot
    b.arm._read_arm_state = read
    if fault == "ok":
        b.arm.tray_action(1,"test_place")
        assert any(c[:3] == (2,0,1900) for c in b.calls)
    else:
        with pytest.raises(RuntimeError, match="Z"):
            b.arm.tray_action(1,"test_place")
        assert not any(c[:3] == (2,0,1900) for c in b.calls)
    assert len(active) == 2 and b.arm._linked_tray_floor is None
