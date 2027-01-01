"""Optical and commissioning transactions on measured image/encoder doubles."""

from __future__ import annotations
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import math
import time
import threading

import numpy as np
from r1_base.protocol import Frame
from r1_mission.actuators import Arm, positions, command
from r1_mission import calibration, commission, drive
from r1_mission.field_layout import default_layout
from r1_mission.geometry import Pose, body_target, displacement
from r1_mission.settings import Settings
from r1_mission.route import preview
from r1_mission.workcell_config import update_file, read_doc
from r1_mission.workcell_geometry import Z_KEYS, model_for
from r1_mission.hand_eye import scanned_model
from r1_mission.polar_pick import camera_pose
from r1_vision.optics_undistort import current
import stack_geometry as bench
from stack_replay import cone
import workflow_checks as workflow
from link_replay import Plant
from ros_host import generated


class Rig:
    """Forward projection from the actual V3 dock. No inverse-model pixels.
    The jaw axis is 35 mm towards the rings, L0=180 mm, X stroke 77.4 mm.
    The camera rides on X/R/Z. Limit this model to one level fixture.
    """

    def __init__(self, folder):
        self.cfg = cfg = workflow.fixture(folder)
        self.paths = cfg.paths
        self.route = preview(default_layout(), 1)
        with Plant(patched=True) as plant:
            plant.ready(cfg)
            self.state = dict(plant.link.state)
            self.diag = dict(plant.link.diag)
        self.cfg.edit(race={"mount_deg": 0.0})
        self.cfg = Settings(cfg.paths).edit(
            doc=dict(
                hand_eye=None, hand_eye_scan=None, camera_ops_extrinsic=None, hand_eye_reference=None
            )
        )
        self.set_pose(Pose(1.2, 2.09, math.pi))
        self.link = NS(fresh=lambda *, diag=False: self.diag if diag else self.state)
        self.cancel = threading.Event()
        self.drive = drive.Drive(self.link, self.cancel)
        self.drive._act = self.nudge
        self.drive.finish = lambda: None
        self.arm = arm = Arm(self.link, self.cfg, self.cancel)
        self.session = calibration.Session()
        self.seq = 0
        self.ring = self
        self.held = None
        self.slot = 1
        self.release = None
        self.frames = {}
        self.feedback = generated().msg
        self.moves = []
        self.steps = []
        self.main = self
        self.visible_cap = False
        self.releases = 0
        self.drop_error = None
        arm.move = self.move
        arm.grip = self.grip
        arm.load = self.load
        arm.unload = self.unload
        self.move(bench.VIEW)

    def work(self, cfg):
        self.arm.cfg = self.cfg = cfg
        return self

    def call(self, op, **params):
        result = commission.dispatch(self, op, params)
        self.work(Settings(self.paths))
        return result

    def set_pose(self, p):
        self.state.update(
            ekf_x_cmm=round(p.x * 1.0e5),
            ekf_y_cmm=round(p.y * 1.0e5),
            ekf_yaw_mdeg=round(1000 * math.degrees(p.yaw)),
        )
        self.base = calibration.at_ops(self.state, 0.0)

    def nudge(self, token, packet, timeout):
        f = Frame("TRAJ_CTRL", 1, packet).fields()
        assert f["token"] == token and f["action"] == 4
        step = f["dx_dmm"] * 0.1, f["dy_dmm"] * 0.1, f["dyaw_cdeg"] * 0.01
        self.set_pose(body_target(self.base, *step))
        self.steps.append(step)

    def emit(self, topic, values):
        cls = {"rings": self.feedback.VisionRings, "materials": self.feedback.VisionMaterials}[topic]
        cls(**values)

    def move(self, target, *, axis=None, **kwargs):
        command(self.arm.cfg, target, axis=axis, loaded=self.arm.loaded)
        for k in axis or "zxr":
            self.state[k + ("_cdeg" if k == "r" else "_cmm")] = round(target[k] * 100)
        self.moves.append(positions(self.state))
        return self.moves[-1]

    def load(self, k):
        assert k == self.slot and not self.arm.loaded
        self.set_grip(True)

    def unload(self, k):
        assert k == self.slot and self.arm.loaded
        self.set_grip(False)

    def set_grip(self, held):
        self.arm.loaded = held
        self.state["grip_flags"] = 11 + 32 * held

    def grip(self, kind):
        v = positions(self.state)
        theta = math.radians(v["r"] - 180.0)
        q = (180.0 + v["x"]) * np.array([math.cos(theta), math.sin(theta)])
        if kind == "open":
            if self.arm.loaded:
                self.release = q
                self.releases += 1
                if self.releases == self.drop_error:
                    self.release = self.release + [3.5, 0.0]
            self.set_grip(False)
        elif kind == "pick":
            assert self.release is not None and math.dist(q, self.release) < 5.0
            self.release = None
            self.set_grip(True)
        else:
            raise ValueError(kind)
        return self.state

    def set_mode(self, mode):
        assert mode == "work"

    def frame(self):
        v = positions(self.state)
        key = (
            self.base,
            self.visible_cap,
            *v.values(),
            None if self.release is None else tuple(self.release),
        )
        if key in self.frames:
            return self.frames[key]
        frame = np.full((1080, 1920, 3), 206, np.uint8)
        a = math.radians(v["r"] - 90.0)
        c, s = math.cos(a), math.sin(a)
        dz = v["z"] - bench.VIEW["z"]

        def adjust(point):
            return point @ np.array([[c, -s], [s, c]]) + [0.0, v["x"]]

        for pt in bench.body(bench.TRUE_WORLD, self.base) + [0.0, 35.0]:
            radii = [r + offset for r in (47.5, 39.0, 31.0, 23.0, 15.0) for offset in (0.82, -0.82)]
            bench.draw(frame, adjust(pt), 0.0, (43, 42, 40), radii, dz=dz)
        if self.release is not None:
            if self.visible_cap:
                cone(
                    frame, adjust(self.release), (25.0, 23.0, 192.0), dz, 60.0, self.releases, glint=True
                )
            else:
                bench.draw_solid(frame, adjust(self.release), (25, 23, 192), dz)
        if len(self.frames) >= 6:
            self.frames.clear()
        self.frames[key] = frame
        return frame

    @contextmanager
    def latest(self, seq, timeout):
        self.seq += 1
        frame = self.frame()
        yield NS(seq=self.seq, bgr=frame, exposure_ns=time.monotonic_ns(), source="soe")


def optical(folder):
    rig = Rig(folder)
    first = rig.base
    scan = rig.call("scan_rings")
    assert scan["cam_on_x"] and abs(scan["height_mm"] - 380) < 1
    rig.set_grip(True)
    coarse = rig.call("single_drop", color=1, x=66.0, r=124.0)
    assert abs(coarse["length_mm"] - 180) < 1.0, coarse
    rig.release = None
    ext = rig.call("extrinsic", stage="STORAGE_1")
    assert rig.session.counts()["fixes"] == 4 and len(rig.steps) == 7
    assert max(map(abs, displacement(first, rig.base))) < 0.1
    old = scanned_model(rig.cfg)
    fine = rig.call("calibrate_three_ring_drop", slot=rig.slot, color=1)
    assert scanned_model(rig.cfg) == old and rig.releases == 7
    assert fine["max_mm"] < 2.0
    rig.cfg.complete(lens=current((1920, 1080), rig.paths.optics))
    return dict(
        scan=scan,
        coarse=coarse,
        external=ext,
        fit=fine,
        moves=len(rig.moves),
        nudges=rig.steps,
        frames=rig.seq,
    ), rig


def reject(fn, fragment=None):
    try:
        fn()
    except (RuntimeError, ValueError, TimeoutError) as exc:
        if fragment:
            assert fragment in str(exc), exc
        return str(exc)
    raise AssertionError("operation should have been vetoed")


def verify_drop(rig):
    diag = []
    # A uniform silhouette with no edge on the cap must not license a grab.
    from r1_vision.materials import measure_materials
    from r1_vision.frustum import FeaturePlane
    from r1_vision.calibration import one_centroid

    plane = FeaturePlane.from_workcell(rig.cfg.doc)
    lens = current((1920, 1080), rig.cfg.paths.optics)
    rig.move(bench.VIEW)
    rig.release = np.array([0.0, -210.0])
    image = rig.frame()
    assert not measure_materials(image, plane=plane, optics=lens)
    assert one_centroid(image, 1, lens, 64.0) is None
    assert one_centroid(image, 1, lens, 64.0, plane=plane)
    rig.release = None
    rig.visible_cap = True
    for ring in (2, 1, 3):
        place = rig.call("test_place", stage="STORAGE_1", slot=rig.slot, ring=ring)
        assert rig.release is not None and not rig.arm.loaded
        goal = np.array([150.0 * (2 - ring), -200.0])
        residual = math.dist(goal, rig.release)
        assert residual < 0.6
        pick = rig.call("test_grab", stage="STORAGE_1", slot=rig.slot, ring=ring, color=1)
        assert rig.release is None and not rig.arm.loaded
        diag.append(
            dict(ring=ring, release_error_mm=residual, place=place["target"], grab=pick["target"])
        )
    rig.visible_cap = False
    old = rig.paths.poses.read_bytes()
    rig.drop_error = rig.releases + 5
    why = reject(lambda: rig.call("calibrate_three_ring_drop", slot=rig.slot, color=1), "保留原手眼")
    assert old == rig.paths.poses.read_bytes()
    cfg = rig.cfg
    camera_pose(cfg, vars(cfg.turntable_view))
    changed = Settings(cfg.paths, doc=dict(cfg.doc, place_view=dict(cfg.doc["place_view"], r=91.0)))
    reject(lambda: changed.complete(lens=lens))
    changed = Settings(
        cfg.paths, doc=dict(cfg.doc, hand_eye_scan=dict(cfg.hand_eye_scan, x_shift_dir=[4.0, 0.0]))
    )
    reject(lambda: changed.complete(lens=lens))
    assert model_for(cfg) != scanned_model(cfg)
    return dict(trials=diag, invalid_verification=why, preserved=True)


def controls(folder):
    cfg = workflow.fixture(folder)
    update_file(cfg.paths.poses, {"vendor": {"guard": "untouched"}})
    with Plant(patched=True) as p:
        p.ready(cfg)
        node, owner, server, bridge, url = workflow.attach(p, cfg)

        def op(name, **payload):
            return owner.control(name, payload)

        assert op("preflight")["ok"]
        rotate = []
        for target in (100.0, 85.0, 75.0, 87.61):
            result = op("rotate", z=target)
            saved = Settings(cfg.paths)
            assert saved.r_safe_z == target and result["r_safe_z_cmm"] == round(target * 100)
            pkt = command(saved, dict(x=22.0, r=102.0, z=45.0))
            assert Frame("ARM_CMD", 3, pkt).fields()["z_lift_gate_cmm"] == round(target * 100)
            assert p.sent_commands()[-1].fields()["axis_or_param"] == 3
            rotate.append(target)
        backup = cfg.paths.arm.read_bytes()
        for target in (-0.01, 0.0, 145.0, 150.0, float("nan")):
            reject(lambda: op("rotate", z=target))
        # A board-side change followed by a failed disk commit is undone
        # with another acknowledged write and a second fresh snapshot.
        with patch.object(commission, "update_file", side_effect=RuntimeError("disk full")):
            reject(lambda: op("rotate", z=94.76), "disk full")
        assert cfg.paths.arm.read_bytes() == backup and p.link.diag["r_safe_z_cmm"] == 8761
        op("ops_scale", scale_x=1.0011, scale_y=0.998, mount_deg=-2.46)
        assert Settings(cfg.paths).scale == (1.0011, 0.998)
        assert (p.link.state["scale_x_x10000"], p.link.state["scale_y_x10000"]) == (10011, 9980)
        assert op("ops_zero")["epoch"] == 11 and owner.drive.transform is None
        for key, z in zip(Z_KEYS, (89.98, 5.5, 65.5, 108.25)):
            assert op("work_z", key=key, value=z)[key] == z
        previous = cfg.paths.poses.read_bytes()
        reject(lambda: op("work_z", key=Z_KEYS[1], value=67.0))
        assert cfg.paths.poses.read_bytes() == previous
        for k, tick in zip(("closed", "center", "open"), (1150, 1611, 2070)):
            assert op("grip_cal", point=k, value=tick)[k + "_raw"] == tick
        for i, tick in enumerate((682, 2048, 3413)):
            assert op("tray_cal", slot=i, value=tick)["captured_mask"] == 7
        assert op("teach", view="travel") == dict(z=134.0, x=0.0, r=90.0)
        saved = Settings(cfg.paths)
        assert saved.doc["vendor"]["guard"] == "untouched" and saved.tray_pose() == dict(
            x=20.0, r=198.0, z=108.25
        )
        assert saved.grip() == (1150, 1611, 2070)
        assert op("preflight")["ok"]
        owner.cameras["main"].locked = False
        report = op("preflight")
        assert not report["ok"] and sum(not x["ok"] for x in report["checks"]) == 1
        owner.cameras["main"].locked = True
        limits = saved.limits
        limits["x"]["max_limit"] = 76.3
        assert op("limits", limits=limits)["x_max_cmm"] == 7630
        assert op("preflight")["ok"]
        conflict = read_doc(cfg.paths.race)
        update_file(cfg.paths.race, {"scale_x": 1.006}, expected=conflict)
        reject(
            lambda: update_file(cfg.paths.race, {"scale_x": 1.005}, expected=conflict), "配置在操作期间"
        )
        assert Settings(cfg.paths).scale[0] == 1.006
        return dict(
            rotate=rotate,
            x_max=76.3,
            rollback_after_write=True,
            claim_check=True,
            four_heights=saved.work_z,
            grip=list(saved.grip()),
            tray=[saved.slot(i) for i in range(3)],
            vendor_preserved=True,
            preflight=6,
        )


def run(folder):
    folder = Path(folder)
    model, rig = optical(folder / "optical")
    import polar_checks

    from match_replay import handoff_test

    trials = verify_drop(rig)
    return dict(
        images=model,
        validation=trials,
        handoff=handoff_test(folder),
        table=polar_checks.run(rig, folder),
        controls=controls(folder / "controls"),
    )
