"""R1 step quantisation is a readback allowance, never a command allowance."""
import json

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, AxisPose, WorkcellPoses
from r1_mission.workcell_config import calibration, checked_pose
from test_align_only import FIXED, STAGES, r1_tour, tour


class Arm:
    def __init__(self, tmp_path, landing):
        path = tmp_path / "arm_calibration.json"
        path.write_text(json.dumps({"arm_limits": {"0": {"max_limit": 100.},
                                                   "2": {"rotate_min_z_mm": 70.}}}))
        self.poses = WorkcellPoses(limits=calibration(path), move_timeout_s=.18,
                                   travel=AxisPose(70., 0., 0.),
                                   turntable_view=AxisPose(100., 25., 5.))
        tt = self.poses.tray_turntable
        tt.captured_mask, tt.settle_s = 7, .04
        tt.load_pose.saved, tt.load_pose.safe_z, tt.load_pose.work_z = True, 100., 30.
        self.poses.below_grab.uv_saved = self.poses.below_grab.grab_z_saved = True
        self.clock = 10.
        self.landing = landing
        self.calls = []
        self.axes = {i: dict(state_name="READY", moving=False, homed=True, motor_ok=True,
                             arrived=True, target=v, pos=v) for i, v in enumerate((20., 0., 0.))}
        self.executor = ArmWorkcellExecutor(self.poses, self.send, self.read, lambda: ({}, {}),
                                             sleep_fn=self.sleep, now_fn=lambda: self.clock)

    def sleep(self, seconds):
        self.clock += seconds

    def read(self):
        return {i: dict(row, rx_mono=self.clock) for i, row in self.axes.items()}

    def send(self, op, axis, value, speed, accel):
        self.calls.append((op, axis, value))
        if op == 2:
            pos = self.landing if axis == 0 else value/100.
            self.axes[axis].update(target=value/100., pos=pos)
        return True, ""

    def move(self, action):
        e = self.executor
        if action == "travel":
            e.move_to_travel()
        elif action == "xr":
            e.move_xr(5., 10., 70.)
        elif action == "view":
            e.move_to_turntable_view()
        elif action == "hover":
            e.pick_below_uv_to_tray(960., 540., 0, dry_run=True)
        elif action == "tray":
            e.tray_action(0, "go_safe")
        else:
            raise AssertionError(action)


@pytest.mark.parametrize("action,goal,live", [
    ("travel", 70., 69.98), ("travel", 70., 69.50), ("xr", 70., 69.99),
    ("xr", 70., 69.50), ("hover", 100., 99.99), ("hover", 100., 99.50),
    ("tray", 100., 99.99), ("tray", 100., 99.50),
])
def test_ready_safe_target_no_repeated_z(tmp_path, action, goal, live):
    a = Arm(tmp_path, live)
    if action == "xr" and live < a.poses.limits["z"]["safe"]:
        # L92 honours the R5.12 absolute motor gate even at a confirmed waypoint.
        for _ in range(2):
            with pytest.raises(RuntimeError, match="Z 旋转联锁"):
                a.move(action)
        assert a.calls == [(2, 0, round(goal*100))]
        return
    a.move(action)
    a.move(action)
    assert [v for op, axis, v in a.calls if op == 2 and axis == 0] == [round(goal*100)]
    assert a.axes[0]["pos"] == live
    if action == "tray":
        assert sum(op == 28 for op, _, _ in a.calls) == 2
    if action in ("hover", "xr"):
        assert [axis for op, axis, _ in a.calls if op == 2] == [0, 1, 2]


@pytest.mark.parametrize("action,goal,live", [
    ("travel", 70., 69.40), ("travel", 70., 68.20), ("xr", 70., 69.49),
    ("hover", 100., 99.20), ("hover", 100., 99.49), ("tray", 100., 99.20),
])
def test_failed_safe_lift_blocks_followups(tmp_path, action, goal, live):
    a = Arm(tmp_path, live)
    with pytest.raises(RuntimeError) as exc:
        a.move(action)
    assert f"live={live:.2f}mm" in str(exc.value) and f"safe={goal:.2f}mm" in str(exc.value)
    assert a.calls == [(2, 0, round(goal*100))] + ([(3, 0, 0)] if goal-live > 1.5 else [])


def test_travel_and_load_targets_stay_strict(tmp_path):
    a = Arm(tmp_path, 69.98)
    a.poses.travel.z = 69.9
    a.poses.tray_turntable.load_pose.safe_z = 69.99
    with pytest.raises(ValueError):
        checked_pose("travel", vars(a.poses.travel), a.poses.limits)
    with pytest.raises(ValueError):
        a.move("travel")
    with pytest.raises(ValueError):
        a.move("tray")
    assert not a.calls


@pytest.mark.parametrize("bad", [dict(moving=True), dict(state_name="MOVING"), dict(homed=False),
                                 dict(fault=1), dict(motor_ok=False), dict(bus_faulted=True)])
def test_readback_never_overrides_motion_or_fault(tmp_path, bad):
    a = Arm(tmp_path, 69.99)
    a.axes[0].update(pos=69.99, target=70., **bad)
    with pytest.raises(RuntimeError):
        a.move("xr")
    assert not a.calls


@pytest.mark.parametrize("target", [None, 69.99, 70.01])
def test_nearby_position_requires_confirmed_safe_command(tmp_path, target):
    a = Arm(tmp_path, 69.99)
    a.axes[0].update(pos=69.99, target=target)
    if target is None:
        del a.axes[0]["target"]
    with pytest.raises(RuntimeError, match="Z 旋转联锁"):
        a.move("xr")
    assert a.calls == [(2, 0, 7000)]


@pytest.mark.parametrize("defect", ["moving", "target", "home_active"])
def test_unconfirmed_z_cannot_use_tolerance_after_lift(tmp_path, defect):
    a = Arm(tmp_path, 69.98)
    send = a.executor._send_arm_cmd
    def missing(*args):
        reply = send(*args)
        if defect == "home_active":
            a.axes[0][defect] = True
        else:
            del a.axes[0][defect]
        return reply
    a.executor._send_arm_cmd = missing
    with pytest.raises(RuntimeError, match="live=69.98mm"):
        a.move("xr")
    assert a.calls == [(2, 0, 7000)] + ([(3, 0, 0)] if defect == "home_active" else [])


@pytest.mark.parametrize("defect", [{}, dict(arrived=False), dict(moving=True), dict(home_active=True),
                                    dict(target=99.99), dict(pos=99.49), dict(pos=101.51)])
def test_manual_tray_no_bypass(tmp_path, defect):
    a = Arm(tmp_path, 99.99)
    a.axes[0].update(pos=99.99, target=100.)
    a.axes[0].update(defect)
    with pytest.raises(RuntimeError):
        a.executor.rotate_tray_to_slot(0)
    if defect:
        with pytest.raises(RuntimeError):
            a.executor.guard_tray(linked=True)
    assert not a.calls


def test_quantised_eight_station_tour(r1_tour):
    t = r1_tour
    def feedback():
        axes = t.r.axis_feedback()
        z = axes["0"]
        z["pos"] = {70.: 69.98, 100.: 99.99, 99.99: 99.98}.get(z["target"], z["pos"])
        return axes
    t.n._read_arm_state = t.n.arm_executor._read_arm_state = feedback
    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert [leg["stage"] for leg in t.legs] == list(STAGES)
    assert all((op == 2 and axis in (0, 1, 2)) or (op == 20 and axis == 2) for op, axis, _ in t.wire)
    assert [z for op, axis, z in t.wire if op == 2 and axis == 0] == [7000] + [10000, 7000, 9999, 7000, 9999, 7000]*2
    assert feedback()["0"]["pos"] == 69.98
    report = json.loads(t.report.read_text(encoding="utf-8"))
    assert [e["stage"] for e in report["station_events"]
            if e["type"] == "ops_update" and e["accepted"]] == list(FIXED)
