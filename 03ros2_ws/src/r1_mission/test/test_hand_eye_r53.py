"""Geometric, motion, failure and station integration checks, no robot needed."""
from dataclasses import asdict
import json
import math
import random
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor, WorkcellPoses, load_workcell_poses
from r1_mission.hand_eye import HandEye, calibrate, fit_hand_eye, sample_plan, stable_pixel, two_point
from r1_mission.station_ops import StationOpsRunner
from r1_mission.workcell_config import calibration, update_file
from r1_mission.workcell_geometry import Z_KEYS, model_for, preview, ring_solution, work_heights


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("theta", [-3.13, -1.57, .6, 2.9])
@pytest.mark.parametrize("length", [100., 149.9, 213.8, 350.])
def test_camera_and_inverse(tmp_path, sign, theta, length):
    limits = calibration(tmp_path/"limits")
    rng = random.Random(123)
    true = HandEye(821.32, 911.7, length, 2.64, theta, sign, 120.)
    obs = [(x, r, *true.forward(x, r)) for x, r in sample_plan(limits)]
    noisy = [(x, r, u+rng.uniform(-.12,.12), v+rng.uniform(-.12,.12)) for x,r,u,v in obs]
    result = fit_hand_eye(noisy, 120.)
    fallback = two_point(obs[2:], 120., ppm=true.ppm, s_r=sign)
    for model in result, fallback:
        assert model.s_r == sign
        for i in range(120):
            x, r = rng.uniform(3, 70), rng.uniform(35, 145)
            xi, ri = model.inverse(*true.forward(x, r), limits=limits)
            assert abs(xi-x) < .5
            assert math.dist(true.forward(xi, ri), true.forward(x, r))/true.ppm < .5
    with pytest.raises(ValueError):
        result.inverse(*true.forward(110., 100.), limits=limits)
    with pytest.raises(ValueError):
        fit_hand_eye([*obs[:3], (*obs[3][:2], 0., 0.)], 120.)


def scene(tmp_path):
    path = tmp_path/"r1_arm/workcell_poses.json"
    cfg = tmp_path/"arm.json"
    update_file(cfg, dict(arm_limits={"0":dict(max_limit=150), "2":dict(rotate_min_z_mm=100)}))
    model = HandEye(960, 1040, 180, 2.5, -math.pi, 1, 125.)
    update_file(path, dict(vendor=1, ground_layer1_z=22., ground_layer2_z=98.,
                           hand_eye=asdict(model), below_grab=dict(grab_z_mm=40.12, sign_x=1),
                           tray_turntable=dict(speed=4095, load_pose=dict(work_z=60., x=20., r=-85., saved=True))))
    for stack in (False, True):
        span = 450. if stack else 375.
        doc = dict(reference=dict(ring_centers_px=[[960-span,540],[960,540],[960+span,540]]),
                   calibrated_view_pose=dict(z=134. if stack else 125.), ppm_stack=3.)
        update_file(tmp_path/"r1_vision"/("ring_station_stack.json" if stack else "ring_station.json"), doc)
    update_file(tmp_path/"r1_mission/station_align.json", dict(turntable=dict(calibrated_view_pose=dict(z=129.))))
    before = path.read_bytes()
    p = load_workcell_poses(path, calibration_path=cfg)
    assert path.read_bytes() == before
    return p


def test_migrate_and_stack(tmp_path):
    p = scene(tmp_path)
    assert p.work_z == dict(zip(Z_KEYS, (40.12, 22., 98., 60.)))
    assert p.tray_turntable.speed == 4095
    assert p.below_grab.sign_x == -1 and p.below_grab.polar_l0_mm == 180
    assert p.auto_safe_z == p.travel.z == p.tray_turntable.load_pose.safe_z == 125.
    assert (p.place_view.z, p.place_view.stack_z, p.turntable_view.z) == (125.,134.,129.)
    assert not any(p.ring_slots_saved.values())
    assert all("error" not in h for h in preview(p).values())
    stack = [(513, 534), (963, 534), (1413, 534)]
    for i in (1,2,3):
        hit = ring_solution(p, i, True, stack)
        assert hit["z"] == 98.
        uv = model_for(p).forward(hit["x"], hit["r"])
        assert uv == pytest.approx((960+(i-2)*375+2.5,535.))
    p.place_view.z = 123.
    with pytest.raises(ValueError, match="观测高度"):
        model_for(p)
    assert work_heights(dict(ground_layer1_z=146.), p.limits)[1] == 148.
    with pytest.raises(ValueError):
        work_heights(dict(ground_layer1_z=149.), p.limits)
    path = tmp_path/"r1_arm/workcell_poses.json"
    update_file(tmp_path/"r1_vision/ring_station_stack.json", dict(calibrated_view_pose=None))
    p = load_workcell_poses(path, calibration_path=tmp_path/"arm.json")
    assert p.place_view.stack_z == p.auto_safe_z


class Bench:
    def __init__(self, tmp_path):
        self.time = 10.
        self.calls = []
        self.axes = {str(i):dict(state_name="READY", homed=True, motor_ok=True, moving=False,
                                 pos=v, target=v, fault=0, arrived=True)
                     for i,v in enumerate((125., 20., 89.97))}
        self.p = scene(tmp_path)
        self.p.tray_turntable.captured_mask = 7
        self.arm = ArmWorkcellExecutor(self.p, self.send, self.read, lambda:({},dict(captured_mask=7)),
                                        now_fn=lambda:self.time, sleep_fn=self.advance)

    def read(self):
        return {k:dict(v, rx_mono=self.time) for k,v in self.axes.items()}

    def advance(self, dt):
        self.time += dt

    def send(self, op, axis, val, speed, accel):
        self.calls.append((op, axis, val))
        self.advance(.01)
        if op == 4:
            self.axes[str(axis)].update(state_name="READY", fault=0)
        if op == 2:
            if axis:
                assert self.axes["0"]["pos"] >= 100.
            self.axes[str(axis)].update(pos=val/100, target=val/100)
        return True, ""


def test_skip_recover_and_tray(tmp_path):
    b = Bench(tmp_path)
    b.arm.move_xr(20.35,90.)
    b.arm.move_z(125.35)
    assert b.calls == [(2,1,2035), (2,2,9000), (2,0,12535)]
    b.calls.clear()
    b.arm.move_xr(20.35,90.)
    b.arm.move_z(125.35)
    assert not b.calls
    b.axes["2"].update(fault=1, state_name="FAULT")
    b.arm.move_xr(20.,90.)
    assert b.calls == [(4,2,0), (2,1,2000)]
    b.axes["0"].update(pos=150.06,target=150.)
    b.arm.guard_tray()
    with pytest.raises(ValueError):
        b.arm.move_z(150.06)
    for z, target in ((151.51,150.), (99.,99.)):
        b.axes["0"].update(pos=z,target=target)
        with pytest.raises(RuntimeError, match="超软上限" if z>150 else "抬至"):
            b.arm.guard_tray()


@pytest.mark.parametrize("change", [dict(fault=n) for n in (2,3,4,128)]+[
    dict(moving=True), dict(estop=True), dict(motor_ok=False), dict(pos=400.),
    dict(motion_blocked=True), dict(bus_faulted=True), dict(homed=False)])
def test_never_reset_hardware(tmp_path, change):
    b = Bench(tmp_path)
    b.axes["2"].update(fault=1,state_name="FAULT")
    b.axes["2"].update(change)
    with pytest.raises((ValueError,RuntimeError)):
        b.arm.move_xr(20.,90.)
    assert not b.calls


@pytest.mark.parametrize("failure", ["", "stop", "lost", "ambiguous", "replay", "jitter"])
def test_four_points(tmp_path, failure):
    b = Bench(tmp_path)
    model = model_for(b.p)
    b.p.hand_eye = {}
    progress, modes = [], []
    b.p.place_view.x, b.p.place_view.r = 0., 90.
    points = sample_plan(b.p.limits, b.p.place_view.r)
    def read():
        assert b.axes["2"]["pos"] == 90 and b.axes["1"]["pos"] == 0
        assert b.axes["0"]["pos"] == 125 and modes[-1] == "material_pickup"
        u, v = model.forward(*points[progress[-1][0]-1])
        if failure == "jitter":
            u += 20*(round(50*b.time)%2)
        row = dict(captured=10. if failure=="replay" else b.time, color_id=4, center_x=u, center_y=v)
        return [row]*(0 if failure=="lost" else 2 if failure=="ambiguous" else 1)
    b.arm._stop_requested = lambda:failure=="stop" and progress and progress[-1][0]==2
    def run():
        return calibrate(b.arm, 0, read, modes.append, lambda i,msg:progress.append((i,msg)))
    if failure:
        with pytest.raises(RuntimeError):
            run()
        assert b.axes["0"]["pos"] >= 100. and not b.p.hand_eye
    else:
        assert run().L0_mm == pytest.approx(model.L0_mm)
        assert [i for i,msg in progress if msg=="夹回"] == [1,2,3,4]
        assert modes == ["material_pickup","idle"]*4
        assert [axis for op,axis,v in b.calls if op==20] == [2,0]*4
    assert modes[-1]=="idle"


def test_rough_storage_real_executor(tmp_path):
    b = Bench(tmp_path)
    runner = StationOpsRunner.__new__(StationOpsRunner)
    runner.arm = b.arm
    runner.place_ok = runner.grab_ok = 0
    runner._log = lambda *a:None
    runner._emit_progress = lambda:None
    stages = []
    def factory(stage):
        stages.append(stage)
        points = ((513,534),(963,534),(1413,534)) if stage=="STORAGE_2" else ((588,540),(963,540),(1338,540))
        return NS(align_station=lambda:NS(aligned=True, fallback=False, radius=0, ring_pixels=points),
                  travel=b.arm.move_to_travel)
    runner.session_factory = factory
    for i in (1,2):
        batch = NS(batch_index=i, rough_rings=(3,1,2), storage_rings=(2,3,1), stacked=i==2)
        runner.run_rough_station(batch)
        runner.run_storage_station(batch)
    assert stages==["ROUGH_1","STORAGE_1","ROUGH_2","STORAGE_2"]
    assert (runner.place_ok, runner.grab_ok)==(12,6)
    assert b.calls.count((2,0,2200))==15 and b.calls.count((2,0,9800))==3
    assert (2,0,6000) in b.calls
    b.arm.pick_ring_to_tray(2,0,stacked=True)
    assert b.calls.count((2,0,9800))==4


def test_no_reference_with_live_ground_and_missing_stale_recovery(tmp_path):
    b = Bench(tmp_path)
    b.p.visual_docs.clear()
    assert ring_solution(b.p, 2, False, ((585,540),(960,540),(1335,540)))["x"] == pytest.approx(20.)
    with pytest.raises(ValueError):
        ring_solution(b.p, 2, True, ((585,540),(960,540),(1335,540)))
    b.axes["2"].update(fault=1,state_name="FAULT")
    frozen = b.read()
    b.arm._read_arm_state = lambda:frozen
    with pytest.raises(RuntimeError, match="READY"):
        b.arm.move_z(125.)
    assert b.calls == [(4,2,0)]
    with pytest.raises(RuntimeError):
        b.arm.move_z(125.)
    assert b.calls == [(4,2,0)]


@pytest.mark.parametrize("state", [dict(limit_sw=True),dict(home_active=True),dict(max_limit=89.)])
def test_no_clear_at_board_limit(tmp_path, state):
    b = Bench(tmp_path)
    b.axes["2"].update(state_name="FAULT",fault=1,**state)
    with pytest.raises(RuntimeError):
        b.arm.move_z(125.)
    assert not b.calls


@pytest.mark.parametrize("z,x,board,allow", [
    (150.06, -.04, 150., True), (150.50, -.50, 150., True),
    (150.51, 0., 151., False), (150., -.51, 150., False),
    (149.50, 0., 149., True), (149.51, 0., 149., False)])
def test_timeout_peer(tmp_path, z, x, board, allow):
    b = Bench(tmp_path)
    b.axes["0"].update(pos=z, max_limit=board)
    b.axes["1"].update(pos=x)
    b.axes["2"].update(fault=1, state_name="FAULT")
    if allow:
        b.arm._position()
        assert b.calls == [(4, 2, 0)] and b.axes["2"]["state_name"] == "READY"
    else:
        with pytest.raises((ValueError, RuntimeError)):
            b.arm._position()
        assert not b.calls


@pytest.mark.parametrize("axis,pos,board", [
    (0, 150.01, 151.), (1, -.01, 80.), (2, 90.01, 90.)])
def test_timeout_candidate(tmp_path, axis, pos, board):
    b = Bench(tmp_path)
    b.axes[str(axis)].update(pos=pos, max_limit=board, state_name="FAULT", fault=1)
    with pytest.raises((ValueError, RuntimeError)):
        b.arm._position()
    assert not b.calls
