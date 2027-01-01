"""V3.1 calibration migration, controller timing and pick-order regressions."""

from dataclasses import replace
import json
import logging
import math
import struct
import threading
from types import SimpleNamespace as NS
from unittest.mock import patch

from r1_base.link import bits
from r1_base.protocol import Frame, pack
from r1_mission import commission, drive, polar_pick
from r1_mission.actuators import Arm, command
from r1_mission.core import Button
from r1_mission.match import Workcell
from r1_mission.settings import Paths, Settings, centi, reachable_top
from r1_mission.transform import Transform
from link_replay import Plant, settings


def reject(call, match, error=ValueError):
    try:
        call()
    except error as exc:
        assert match in str(exc), str(exc)
    else:
        raise AssertionError(match)


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False), "utf8")


def state(**kw):
    defaults = dict(sys_flags=bits("STOPPED"), z_stat=18, x_stat=18, r_stat=18, grip_flags=11)
    return Frame("ROBOT_STATE", 1, pack("ROBOT_STATE", **{**defaults, **kw})).fields()


class Echo:
    """Simulated 50 Hz state and a separate post-ACK 0x82, no live serial port."""

    def __init__(self, cfg):
        self.clock = NS(samples=[])
        self.diag = dict(
            uptime_ms=1000,
            r_safe_z_cmm=centi(cfg.r_safe_z),
            r_backlash_cdeg=centi(cfg.r_backlash_deg),
            x_backlash_cmm=centi(cfg.x_backlash_mm),
            z_max_cmm=centi(cfg.z_max),
            x_max_cmm=centi(cfg.x_max),
        )
        self.state = state(x_cmm=700, r_cdeg=3500)
        self.calls, self.reads = [], []

    def fresh(self, diag=False):
        return self.diag if diag else self.state

    def request(self, name, packet, **kw):
        fields = Frame(name, 1, packet).fields()
        self.calls.append((name, packet, fields))
        if name == "OPS_CTRL":
            x, y, yaw = struct.unpack_from("<3f", fields["arg"])
            self.state.update(scale_x_x10000=round(x * 10000), scale_y_x10000=round(y * 10000))
        return dict(received_ns=len(self.calls) * 1_000_000)

    def wait(self, test, timeout, *, after, diag=False, **kw):
        self.reads.append((diag, after))
        data = self.fresh(diag=diag)
        if diag:
            assert not test(data), "旧诊断不应通过"
            data = dict(data, uptime_ms=data["uptime_ms"] + 20)
        assert test(data), data
        return data

    def send(self, name, packet):
        self.calls.append((name, packet, Frame(name, 1, packet).fields()))


def compatibility(folder):
    paths = Paths(folder)
    arm = dict(
        arm_limits={
            "0": dict(max_limit=150.0),
            "1": dict(max_limit=80.0),
            "2": dict(rotate_min_z_mm=100.0),
        }
    )
    poses = dict(place_view=dict(z=150.0, x=79.02, r=35), ring1=dict(x=79.02))
    legacy = dict(ops_mount_yaw_deg=2.5, ops_scale_xy=[1.018, 1.005], ops_pos_scale=0.983)
    for path, doc in ((paths.arm, arm), (paths.poses, poses), (paths.ops, legacy)):
        write(path, doc)
    source = {p: p.read_bytes() for p in (paths.arm, paths.poses, paths.ops)}
    cfg = Settings(paths)
    assert (
        cfg.z_max == cfg.place_view.z == 150 and cfg.place_view.x == cfg.doc["ring1"]["x"] == 79.02
    )
    assert cfg.scale == (1.018, 1.005) and cfg.mount == 2.5 and cfg.r_safe_z == 100
    assert "place_view" not in cfg.problems
    link = Echo(cfg)
    drive.sync(link, cfg, launch=True)
    assert len(link.calls) == 2 and link.reads == [(False, 1_000_000), (True, 2_000_000)]
    name, packet, fields = link.calls[0]
    angle = Transform.at_start((0, 0, 0), cfg.mount).yaw_offset
    assert name == "OPS_CTRL" and len(packet) == 28
    assert packet == struct.pack("<BBH3f12x", 6, 0, 0, 1.018, 1.005, math.radians(-2.5))
    assert fields["arg"][8:12] == struct.pack("<f", angle)
    assert not paths.race.exists()
    edit = cfg.edit(race={"zone": 2, "scale_y": 0.995})
    assert edit.scale == (1.018, 0.995) and edit.mount == 2.5
    assert json.loads(paths.race.read_bytes()) == {"zone": 2, "scale_y": 0.995}
    commission.scale_write(
        cfg=edit, link=link, cancel=None, d=dict(scale_x=1, scale_y=1.001, mount_deg=-2)
    )
    assert link.calls[-1][1][12:16] == struct.pack("<f", math.radians(2))
    assert all(path.read_bytes() == raw for path, raw in source.items())
    assert Settings(paths).mount == -2 and Settings(paths).scale == (1.0, 1.001)
    write(paths.ops, {"ops_mount_yaw_deg": -1.75, "ops_pos_scale": 0.9821})
    for race, pair, yaw in (
        ({}, (0.9821, 0.9821), -1.75),
        ({"scale_x": 1}, (1.0, 0.9821), -1.75),
        ({"mount_deg": 0}, (0.9821, 0.9821), 0),
    ):
        snap = Settings(paths, race=race)
        assert snap.scale == pair and snap.mount == yaw
    write(paths.ops, {"ops_scale_xy": [1.0]})
    reject(lambda: Settings(paths, race={}), "ops_scale_xy")
    assert Settings(paths).mount == -2
    write(paths.ops, {"ops_pos_scale": 1.11})
    reject(lambda: Settings(paths, race={}), "OPS 倍率")
    default = Settings(paths, arm={}, doc={})
    assert (default.z_max, default.x_max) == (150, 77.4)
    wide = Settings(paths, arm=dict(arm_limits={"0": {"max_limit": 155}, "1": {"max_limit": 85}}))
    assert wide.z_max == 155 and wide.x_max == 85
    for i, value in enumerate((155.01, 85.01)):
        reject(
            lambda: Settings(paths, arm=dict(arm_limits={str(i): {"max_limit": value}})), "最大值"
        )
    return dict(
        z=cfg.z_max,
        x=cfg.place_view.x,
        mount=cfg.mount,
        scale=cfg.scale,
        yaw_f32=struct.unpack_from("<f", packet, 12)[0],
        frame=packet.hex(),
        preserved=len(source),
        post_ack=link.reads[:2],
    )


def optics(folder):
    from workflow_checks import fixture
    from r1_mission.supervisor import Supervisor

    cfg = fixture(folder)
    paths = cfg.paths
    assert cfg.complete()
    owner = NS(
        paths=paths,
        diagnostics=lambda: {},
        report={},
        session=NS(counts=lambda: {}),
        route_error="",
        drive=NS(metrics={}),
        activity="",
        ready_session=None,
        link=NS(error="", ready=False, unmatched=0),
    )
    old = {"HSV": {"red": [0, 5]}}
    write(paths.colors, old)
    initial = paths.colors.read_bytes()
    reject(cfg.complete, "lab.samples_bgr")
    assert "lab.samples_bgr" in Supervisor.config(owner)["config"]["problems"]["color"]
    assert paths.colors.read_bytes() == initial
    write(paths.colors, {"lab": {"samples_bgr": {"1": [[20, 30, 210]] * 4}}})
    assert cfg.complete()
    original = paths.optics.read_bytes()
    different = json.loads(original)
    different["K"][0][0] += 5.0
    write(paths.optics, different)
    reject(cfg.complete, "camera_intrinsics.json")
    assert "不一致" in Supervisor.config(owner)["config"]["problems"]["optics"]
    paths.optics.write_bytes(original)
    assert cfg.complete() and not cfg.calibration_problems()
    return dict(old_lab_rejected=True, intrinsics_mismatch=True, recovered_without_restart=True)


def motion(folder):
    cfg = settings(folder)
    link = Echo(cfg)
    gate = centi(cfg.r_safe_z)
    retract = {}
    for delta in (0, 1, 49, 50, 51):
        link.calls.clear()
        link.state.update(z_cmm=gate + delta)
        arm = Arm(link, cfg, threading.Event())
        arm._wait = lambda *a, **k: link.state
        arm.move(vars(cfg.travel), handoff=True)
        commands = [fields["cmd"] for _, _, fields in link.calls]
        assert commands == ([2] if delta < 50 else [1, 1, 1])
        retract[str(delta)] = commands
    levels = []
    for top in range(14990, 15001):
        limits = {"0": dict(max_limit=top / 100), "2": dict(rotate_min_z_mm=100)}
        snap = Settings(cfg.paths, arm=dict(arm_limits=limits), doc={}, race={})
        target = dict(z=top / 100, x=14, r=100)
        packet = command(snap, target)
        msg = Frame("ARM_CMD", 1, packet).fields()
        floor = msg["z_cruise_cmm"]
        assert floor == msg["z_final_cmm"] == reachable_top(top / 100)
        assert floor * 3600 <= (top * 3600 // 4000) * 4000 < (floor + 1) * 3600
        assert floor == (top if top % 10 == 0 else top - 1)
        assert centi(target["z"]) == centi(snap.z_max) == top and msg["z_lift_gate_cmm"] == 10000
        if top % 10:
            reject(lambda: command(snap, dict(target, z=(top - 1800) / 100), short=True), "编码器")
        levels.append(floor)

    cancel = threading.Event()
    motor = drive.Drive(link, cancel)
    clock = NS(now=1_000_000_000)
    clock.monotonic_ns = lambda: clock.now

    def delayed(*args, **kwargs):
        assert motor.active is None and kwargs["timeout"] == 0.08
        clock.now += 250_000_000

    def failed(*args, **kwargs):
        assert motor.active is None
        raise TimeoutError("ACK")

    with patch.object(drive, "time", clock):
        link.request = delayed
        motor._act(92, pack("TRAJ_CTRL", action=1, token=92), 8)
        assert motor.active == (92, clock.now, 8) and motor.observed_ns == clock.now
        motor.abort()
        link.request = failed
        reject(lambda: motor._act(93, b"", 8), "ACK", TimeoutError)
        assert (
            not motor.active
            and link.calls[-1][2]["action"] == 3
            and link.calls[-1][2]["token"] == 93
        )

    finish = threading.Event()
    entered = threading.Event()

    def profile(mode):
        entered.set()
        assert mode == "work" and finish.wait(1.0)

    def feedback(check):
        assert entered.wait(1.0)
        finish.set()

    cell = Workcell(
        NS(finish=feedback),
        NS(cancel=cancel, complete_fold=lambda: None, check=lambda: None),
        NS(set_mode=profile),
        None,
        None,
        None,
    )
    try:
        cell.profiles.submit(lambda: None).result(timeout=1)
        with patch.object(threading.Thread, "start", side_effect=AssertionError("late worker")):
            cell.arrive(NS(stage="QR_SCAN"), True)
        assert finish.is_set()
    finally:
        cell.profiles.shutdown()
    return dict(
        handoff=retract, top_cmm=levels, ack_delta_ms=250, rejected_abort=93, parallel_mode=True
    )


def pd1():
    rows = []
    assert Button.RESPONSE_S == 2.0
    for patched in (False, True):
        for ms in (65, 1999, 2000, 2001, 4100):
            with Plant(patched=patched) as p:
                p.step(510)
                p.fw.plant_pd1(1)
                p.step(ms)
                p.fw.plant_pd1(0)
                p.step(150)
                events = list(p.link.events)
                assert len(events) == 1 and events[0][0] == (
                    "PD1_SHORT" if ms < 2000 else "PD1_LONG"
                )
                rows.append([patched, ms, events[0][0]])
    return rows


def split_pick(folder):
    import commission_checks
    from polar_checks import Table
    from r1_mission import stations

    folder.mkdir(exist_ok=True, parents=True)
    # The static calibration images have no real camera clock. Advance their
    # timestamps at 30 Hz, as in partial_rings, independently of CPU emulation.
    # Leave the separate commission stage and all production deadlines intact.
    now = 10**12

    def exposure():
        nonlocal now
        now += 33_333_333
        return now

    with (
        patch.object(commission_checks, "time", NS(monotonic_ns=exposure)),
        patch.object(stations, "time", NS(monotonic_ns=lambda: now)),
    ):
        _, rig = commission_checks.optical(folder / "rig")
    assert now == 10**12 + rig.seq * 33_333_333 and rig.seq > 0
    prepared = rig.seq
    table = Table(rig, 40.0, 1)
    original = polar_pick.measure_materials
    calls = []

    def noisy(*args, **kwargs):
        hits = list(original(*args, **kwargs))
        obj = next((h for h in hits if h.color_id == 1), None)
        if obj is None:
            return hits
        calls.append(len(calls) + 1)
        if len(calls) == 1:
            return hits + [replace(obj, color_id=4, center_x=obj.center_x + d) for d in (-1, 1, 2)]
        if len(calls) <= 3:
            return hits + [replace(obj, center_x=obj.center_x + 1.25)]
        return hits

    # Optional QEMU-only functional replay. Hough retries operate on the
    # table's simulated exposures here, never in the normal host regression.
    from contextlib import nullcontext
    import os
    from r1_vision import turntable_detect

    replay = os.environ.get("R1_TEST_TABLE_FRAME_CLOCK") == "1"
    model = NS(perf_counter=table.monotonic)
    clock = patch.object(turntable_detect, "time", model) if replay else nullcontext()
    print("Polar setup Hough clock:", "exposure model" if replay else "wall", flush=True)
    log = logging.getLogger(polar_pick.__name__)
    with (
        clock,
        patch.object(polar_pick, "measure_materials", noisy),
        patch.object(log, "warning") as warning,
    ):
        result = table.play(folder)
        assert len(calls) > 3 and warning.call_count == 1, (calls, warning.call_count)
    assert result["moves"] == 1 and table.hold == 1
    return dict(
        setup_frames=prepared,
        setup_hz=30,
        hough_clock="exposure model" if replay else "wall",
        non_target_splits=1,
        target_splits=2,
        throttled_warnings=1,
        clean_frames=len(calls) - 3,
        confirmed_grips=table.hold,
        contact_mm=result["contact_error_mm"],
    )


def peer_limits(folder):
    """Use the real V6 arm_init, request parser, encoder predicate and diagnostic writer."""
    import ctypes as c

    checks = []
    for patched in (False, True):
        for top in range(14990, 15001):
            paths = Paths(folder / f"{int(patched)}-{top}")
            arm = {
                "0": dict(max_limit=top / 100),
                "1": dict(max_limit=80.0),
                "2": dict(rotate_min_z_mm=100.0),
            }
            write(paths.arm, dict(arm_limits=arm))
            write(paths.ops, dict(ops_mount_yaw_deg=2.5, ops_scale_xy=[1.018, 1.005]))
            write(paths.poses, dict(place_view=dict(x=79.02, z=top / 100, r=35)))
            cfg = Settings(paths)
            saved = {p: p.read_bytes() for p in (paths.arm, paths.ops, paths.poses)}
            with Plant(patched=patched) as peer:
                # Restart the simulated arm before homing. Firmware refuses Z
                # limit updates after HOME, even when the chassis is stationary.
                fw = peer.fw
                fw.arm_init.restype = c.c_uint8
                fw.z_floor_reachable.argtypes = [c.c_int32]
                fw.z_floor_reachable.restype = c.c_uint8
                assert fw.arm_init() == 1
                peer.step(505)
                assert not peer.link.fresh()["z_stat"] & 16
                diag = drive.sync(peer.link, cfg, launch=True)
                assert [diag[k] for k in ("z_max_cmm", "x_max_cmm", "r_safe_z_cmm")] == [
                    top,
                    8000,
                    10000,
                ]
                state = peer.link.fresh()
                assert (state["scale_x_x10000"], state["scale_y_x10000"]) == (10180, 10050)
                packet = peer.sent_commands()[0]
                assert packet.name == "OPS_CTRL" and packet.payload == struct.pack(
                    "<BBH3f12x", 6, 0, 0, 1.018, 1.005, math.radians(-2.5)
                )
                cmd = Frame("ARM_CMD", 1, command(cfg, vars(cfg.place_view))).fields()
                floor = cmd["z_cruise_cmm"]
                assert cmd["z_final_cmm"] == floor and fw.z_floor_reachable(floor)
                assert not fw.z_floor_reachable(floor + 1)
                assert (
                    all(p.read_bytes() == data for p, data in saved.items())
                    and not paths.race.exists()
                )
                checks.append([int(patched), top, floor])
                if top == 15000:

                    def rotate(z):
                        return commission.set_limits(
                            paths, peer.link, threading.Event(), "rotate", dict(z=z)
                        )

                    assert rotate(145.0)["r_safe_z_cmm"] == 14500
                    assert Settings(paths).r_safe_z == 145.0
                    before = paths.arm.read_bytes()
                    count = len(peer.sent_commands())
                    reject(lambda: rotate(150.01), "校准区间")
                    reject(lambda: rotate(155.01), "旋转安全高度")
                    assert paths.arm.read_bytes() == before and len(peer.sent_commands()) == count
                    assert rotate(100.0)["r_safe_z_cmm"] == 10000
    return dict(cases=checks, axis_readback=True, elevated_gate=145.0, overshoot_rejected=True)


def run(folder):
    return dict(
        legacy=compatibility(folder / "car"),
        optical=optics(folder / "bind"),
        motion=motion(folder / "arm"),
        button=pd1(),
        splits=split_pick(folder / "picks"),
        peer_limits=peer_limits(folder / "peer"),
    )
