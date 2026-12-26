"""Real station/executor path with independent measured positions and F429 targets."""
import math

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, AxisPose, PlaceView, WorkcellPoses
from r1_mission.station_nudge import MotionError
from r1_mission.station_session import StationSession
from r1_mission.workcell_config import calibration
from test_station_closed_loop import Rig


class Bench:
    """A READY drive can report a new timestamp but still echo its old target."""
    def __init__(self, tmp_path, stage="ROUGH_1", *, travel=False):
        r = self.rig = Rig(tmp_path, stage)
        limits = calibration(tmp_path/"arm_calibration.json")
        self.poses = WorkcellPoses(
            limits=limits, move_timeout_s=.36,
            travel=AxisPose(99.99, 0., 89.97),
            qr_view=AxisPose(100., 0., 90.),
            turntable_view=AxisPose(100., 40.01, 90.),
            place_view=PlaceView(99.99, 0., 89.97, stack_z=120.01))
        self.arm = ArmWorkcellExecutor(
            self.poses, self.send, self.read, lambda: ({"pos": 1809, "moving": False, "online": True, "rx_mono": r.time}, {}),
            sleep_fn=r.advance, now_fn=lambda: r.time)
        self.session = StationSession(
            stage, r.nominal, motion=r.drive, arm=self.arm, store=r.store,
            poses=lambda: self.poses, position=self.read, wait_arm=r.wait_arm,
            vision=r.mode, read_frame=lambda layer: r.captured, event=r.trace.append,
            update=r.update)
        pose = vars(self.poses.travel) if travel else self.session.view
        self.pos = [pose[k] for k in "zxr"]
        self.target = list(self.pos)
        self.delay = .09
        self.pending = {}
        self.calls = []
        self.include_target = True
        self.integer_keys = False
        self.locked_reads = 0
        self.z_error = 0.

    def send(self, op, axis, cmm, speed, accel):
        assert op == 2 and axis not in self.pending
        assert not any(self.rig.vel_out)
        if axis:
            assert self.pos[0] >= self.poses.limits["z"]["safe"]
        k = "zxr"[axis]
        assert (speed, accel) == (getattr(self.poses, k+"_speed"), getattr(self.poses, k+"_accel"))
        self.calls.append((axis, cmm))
        self.pending[axis] = (self.rig.time+self.delay, cmm/100.)
        return True, ""

    def read(self):
        now = self.rig.time
        for axis, (due, goal) in list(self.pending.items()):
            if now >= due-1e-9:
                self.pos[axis] = goal + (self.z_error if axis == 0 else 0.)
                self.target[axis] = goal
                del self.pending[axis]
        if self.session._lock is not None:
            self.locked_reads += 1
        state = {}
        for axis, pos in enumerate(self.pos):
            row = dict(pos=pos, moving=False, state_name="READY", homed=True,
                       motor_ok=True, rx_mono=now, fault=0)
            if self.include_target:
                row["target"] = self.target[axis]
            state[axis if self.integer_keys else str(axis)] = row
        return state


@pytest.mark.parametrize("stage,old,commands", [
    ("ROUGH_1", {0: 100., 2: 90.}, [(2, 8997), (0, 9999)]),
    ("STORAGE_1", {2: 90.}, [(2, 8997)]),
    ("STORAGE_2", {0: 120.}, [(0, 12001)]),
    ("RAW_PICK_1", {1: 40.}, [(1, 4001)]),
    ("QR_SCAN", {0: 99.99, 2: 89.97}, [(2, 9000), (0, 10000)]),
])
def test_sync_before_enter_lock(tmp_path, stage, old, commands):
    b = Bench(tmp_path, stage)
    for axis, target in old.items():
        b.target[axis] = target
    b.session._enter()
    assert b.locked_reads and not b.session._arm_check()
    assert b.calls == commands and not b.pending and not b.arm._sent
    assert all(b.target[i] == cmm/100 for i, cmm in commands)
    print(stage, "old", old, "MOVE_ABS", b.calls, "confirmed", b.target)


@pytest.mark.parametrize("stage", ["QR_SCAN", "RAW_PICK_1", "RAW_PICK_2"])
def test_sync_before_travel_lock(tmp_path, stage):
    b = Bench(tmp_path, stage, travel=True)
    b.target[:] = [100., .01, 90.]
    b.session.travel()
    assert b.calls == [(1, 0), (2, 8997), (0, 9999)]
    assert b.target == [99.99, 0., 89.97] and not b.pending and b.locked_reads > 1
    assert b.session._lock is None and not any(b.rig.vel_out)


@pytest.mark.parametrize("stage", ["QR_SCAN", "ROUGH_1", "RAW_PICK_1", "STORAGE_2"])
def test_already_synced_no_command(tmp_path, stage):
    b = Bench(tmp_path, stage)
    b.session._enter()
    assert not b.session._arm_check() and b.locked_reads and not b.calls
    b.session._release()
    b.pos[:] = b.target[:] = [99.99, 0., 89.97]
    b.session.travel()
    assert not b.calls


@pytest.mark.parametrize("axis", [0, 1, 2])
@pytest.mark.parametrize("active", [True, False])
def test_external_one_count_retarget_after_lock(tmp_path, axis, active):
    b = Bench(tmp_path)
    b.session._enter()
    b.target[axis] += .01
    before = b.rig.time
    with pytest.raises(MotionError, match="ZXR"[axis] + " 轴目标改变.*target=.*lock="):
        b.session._arm_check(moving=active)
    assert b.rig.time == before and not b.calls


@pytest.mark.parametrize("old", [99.98, math.nan, math.inf, -math.inf, None, "invalid"])
def test_wait_rejects_fresh_ready_with_wrong_or_invalid_target(tmp_path, old):
    b = Bench(tmp_path)
    b.pos[0] -= 1.
    b.target[0] = old
    b.delay = math.inf
    with pytest.raises(RuntimeError, match="timed out waiting for axes"):
        b.arm.move_to_place_view()
    assert b.calls == [(0, 9999)] and 0 in b.arm._sent


@pytest.mark.parametrize("target", [math.nan, math.inf, -math.inf, "invalid", None])
def test_bad_feedback_replaced_once_and_confirmed(tmp_path, target):
    b = Bench(tmp_path)
    b.target[2] = target
    b.session._enter()
    assert b.calls == [(2, 8997)] and not b.session._arm_check()


def test_relock_once_when_position_matches_but_echo_differs(tmp_path):
    b = Bench(tmp_path)
    b.target[0] = 100.
    start = b.rig.time
    b.arm.move_to_place_view()
    assert b.rig.time >= start + b.delay - 1e-9
    assert b.calls == [(0, 9999)] and not b.pending
    b.arm.move_to_place_view()
    assert b.calls == [(0, 9999)]


def test_rounding_and_integer_axis_keys(tmp_path):
    b = Bench(tmp_path)
    b.integer_keys = True
    b.pos[:] = b.target[:] = [99.99, 40.01, -89.97]
    pose = AxisPose(99.991, 40.009, -89.971)
    b.arm.move_to_pose(pose)
    assert not b.calls
    b.target[2] = -89.98
    b.arm.move_to_pose(pose)
    assert b.calls == [(2, -8997)] and not b.pending


def test_legacy_without_target_uses_position(tmp_path):
    b = Bench(tmp_path)
    b.include_target = False
    b.arm.move_to_place_view()
    assert not b.calls
    b.pos[:] = [95., 10., 0.]
    b.arm.move_to_place_view()
    assert b.calls == [(1, 0), (2, 8997), (0, 9999)]
    assert not b.pending


def test_xr_clearance_is_a_floor_and_target_at_floor_is_synced(tmp_path):
    b = Bench(tmp_path)
    b.target[0] = 100.
    b.arm.move_xr(0., 89.97, 99.99)
    assert b.calls == [(0, 9999)] and b.target[0] == 99.99
    b.arm.move_xr(0., 89.97, 75.)
    assert b.calls == [(0, 9999)]  # never lower Z just for clearance


def test_resync_rotation_below_safe_z_lifts_first(tmp_path):
    b = Bench(tmp_path)
    b.pos[0] = b.target[0] = 65.
    b.pos[2] = b.target[2] = 92.
    b.arm.move_to_pose(AxisPose(65., 0., 89.97))
    assert b.calls == [(0, 7500), (2, 8997), (0, 6500)]


def test_failed_lift_never_resyncs_xr(tmp_path):
    b = Bench(tmp_path)
    b.pos[0] = b.target[0] = 65.
    b.pos[2] = b.target[2] = 92.
    b.z_error = -.51  # Outside the settled, correctly echoed half-millimetre range.
    with pytest.raises(RuntimeError, match="低于旋转联锁"):
        b.arm.move_to_place_view()
    assert b.calls == [(0, 7500)]
