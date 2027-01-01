"""Exclusive, feedback driven bench operations. No calibration is auto-promoted from a preview."""

from __future__ import annotations
from dataclasses import asdict
import math
import secrets
import time

import numpy as np
from r1_base.link import bits
from r1_vision import color_lab
from r1_vision.calibration import one_centroid, six_card
from r1_vision.frustum import FeaturePlane
from r1_vision.materials import measure_materials
from r1_vision.optics_undistort import current, board_corners, calibrate_intrinsics, planar_pose
from r1_vision.ring_detect import load_ring_cfg, direct_axes
from r1_vision.stacked_detect import calibrate
from r1_vision.turntable_detect import TurntableDetector
from .actuators import grip_holding, positions, ready
from .camera_ops_extrinsic import active, Fix, solve_extrinsic, ground_pixels
from .drop_calibration import (
    drop_error,
    fit_three_ring_drop,
    measure_parallax,
    measured_base,
    projected_ground,
    release_residual,
)
from .ring_assist import trim_for, transformed_uv
from .geometry import Pose, body_target, displacement
from .hand_eye import (
    fit_ring_motion_scan,
    solve_from_scan_and_ring,
    solve_from_scan_and_drop,
    scanned_model,
    validate_scan,
    _binding,
)
from .polar_pick import PolarPick
from .race_preflight import stationary
from .settings import checked, integer, bounded
from .station_calibration import view_pose
from .stations import frame_after, observe_rings, point_pose, Station
from .transform import Transform
from .workcell_config import update_file
from .workcell_geometry import model_for


class Session:
    """Transient observations never survive a process restart."""

    def __init__(self):
        self.boards = []
        self.fixes = []
        self.anchor = None
        self.board_spec = None
        self.release = None

    def counts(self):
        return dict(boards=len(self.boards), fixes=len(self.fixes))


def at_ops(s, angle):
    yaw = math.radians(0.001 * s["ekf_yaw_mdeg"] - angle)
    return Pose(s["ekf_x_cmm"] * 1.0e-5, s["ekf_y_cmm"] * 1.0e-5, yaw)


def bind_dock(drive, cfg, route, stage):
    """Operator-confirmed stationary anchor for a commissioning nudge only."""
    if stage not in ("ROUGH_1", "STORAGE_1", "STORAGE_2"):
        raise ValueError("请选择实际停靠的加工区或暂存区")
    expected = route.points[next(i for i, v in enumerate(route.legs, 1) if v.stage == stage)]
    state = drive.link.fresh()
    if (
        not stationary(state)
        or not state["sys_flags"] & bits("OPS_ZUPT")
        or state["ops_age_ms"] > 50
        or not state["ops_epoch_id"]
    ):
        raise RuntimeError("底盘或 OPS 尚未稳定")
    tf = Transform.at_start(expected, cfg.mount)
    q = tf.apply(state)
    # Rigidly anchor the current measurement, without setting or zeroing OPS.
    angle = tf.angle + math.remainder(expected[2] - q[2], math.tau)
    c, s = math.cos(angle), math.sin(angle)
    x, y = state["ekf_x_cmm"] * 1e-5, state["ekf_y_cmm"] * 1e-5
    drive.transform = Transform(
        expected[0] * 0.001 - c * x + s * y,
        expected[1] * 0.001 - s * x - c * y,
        angle,
        tf.yaw_offset,
    )
    drive.field, drive.epoch = route.field, state["ops_epoch_id"]
    drive.check(state)
    return expected


class Calibration:
    def __init__(self, work, session, route):
        self.work, self.session, self.route = work, session, route
        self.arm, self.drive, self.cam = work.arm, work.drive, work.main
        self.cfg, self.emit = self.arm.cfg, work.emit
        self.link = self.drive.link

    def lens(self, required=True):
        lens = current((1920, 1080), self.cfg.paths.optics)
        if required and not lens.enabled:
            raise ValueError("先标定 1080p 内参与工作平面")
        return lens

    def check(self):
        s = self.arm.check()
        if not stationary(s):
            raise RuntimeError("请先停稳四轮")
        return s

    def pose(self):
        s = self.check()
        if not all(ready(s, k) for k in "zxr") or s["sys_flags"] & bits("ARCH_ACT"):
            raise ValueError("请先回零并等待三轴停稳")
        return self.arm.pose(s)

    def ops(self, wait_s=2.0):
        need = bits("OPS_ZUPT OPS_OK GYRO_OK")
        deadline = time.monotonic() + max(0.0, float(wait_s))
        while True:
            s = self.check()
            if s["sys_flags"] & need == need and s["ops_age_ms"] <= 50:
                return s
            if time.monotonic() >= deadline:
                raise RuntimeError("等待 OPS 零速与有效姿态")
            time.sleep(0.05)

    def image(self):
        self.cam.set_mode("work")
        return frame_after(self.cam, self.check, lambda frame: (frame.bgr.copy(), ""))

    def optics(self, op, d):
        bank = self.session
        if op == "lens_clear":
            bank.boards.clear()
            bank.board_spec = None
            return bank.counts()
        path = self.cfg.paths.optics
        if op == "lens_solve":
            lens, rms = calibrate_intrinsics(bank.boards, (1920, 1080))
            info = dict(
                rms_px=rms,
                frames=len(bank.boards),
                fx_px=round(float(lens.K[0, 0]), 1),
                fy_px=round(float(lens.K[1, 1]), 1),
                dist=[round(float(x), 4) for x in lens.dist],
                levelled=False,
            )
        else:
            spec = (
                integer(d["cols"], 3, 26, "内角列"),
                integer(d["rows"], 3, 26, "内角行"),
                bounded(d["step"], 2, 120, "方格 mm"),
            )
            if op == "lens_capture" and bank.boards and bank.board_spec != spec:
                raise ValueError("请清空样本后再改变标定板规格")
            points = board_corners(self.image(), spec[:2], spec[2])
            if points is None:
                raise ValueError("未见完整棋盘格")
            if op == "lens_capture":
                if len(bank.boards) >= 48:
                    raise ValueError("最多保留 48 组内参样本")
                if any(
                    np.mean(np.linalg.norm(points[1] - other[1], axis=1)) < 3.0
                    for other in bank.boards
                ):
                    raise ValueError("请改变棋盘角度及视场位置")
                bank.board_spec = spec
                bank.boards.append(points)
                try:
                    import json as _json
                    from pathlib import Path as _Path
                    _Path("/tmp/lens_boards_debug.json").write_text(
                        _json.dumps(
                            {
                                "spec": list(spec),
                                "frames": [
                                    {"obj": p[0].tolist(), "img": p[1].tolist()}
                                    for p in bank.boards
                                ],
                            }
                        ),
                        encoding="utf8",
                    )
                except Exception:
                    pass
                return bank.counts()
            if op != "lens_level":
                raise ValueError("无效光学操作")
            self.at_view()
            lens, info = planar_pose(*points, self.lens())
            info["levelled"] = True
        update_file(path, {**lens.document(), "fit": info}, replace_keys={"fit"})
        bank.fixes.clear()
        return info

    def color(self, op, d):
        frame = self.image()
        path = self.cfg.paths.colors
        if op == "calib_six":
            return six_card(frame, d["rect"], path)
        cid = integer(d["color"], 1, 6, "颜色")
        if op == "calib_rect":
            return color_lab.calib_rect(frame, cid, d["rect"], path)
        x, y, w, h = map(float, d["rect"])
        return color_lab.calib_auto(frame, cid, (x + w / 2, y + h / 2), min(w, h) / 2, path)

    def at_view(self):
        pos = self.pose()
        v = view_pose(self.cfg, "rings")
        if any(abs(v[k] - pos[k]) > 0.35 for k in "zxr"):
            raise ValueError("请先到达示教的三环观测位")
        return pos

    def rings(self, *, require=True, with_axes=False):
        self.cam.set_mode("work")
        profile = direct_axes(
            load_ring_cfg(self.cfg.paths.ring_station_path),
            self.cfg.camera_ops_extrinsic if with_axes else None,
        )
        return observe_rings(
            self.cam, self.check, profile, self.lens(), self.emit, all_three=require
        )

    def scan_rings(self):
        if grip_holding(self.check(), self.cfg):
            raise ValueError("请清空夹爪与三环")
        self.ops()
        v = view_pose(self.cfg, "rings")
        poses = dict(
            P0=v,
            PZ=dict(v, z=v["z"] - 35),
            PL=dict(v, r=v["r"] - 10),
            PR=dict(v, r=v["r"] + 10),
            PX=dict(v, x=v["x"] + 12),
        )
        for target in poses.values():
            for k in "zxr":
                checked(k, target[k], self.cfg.limits)
        lens = self.lens()
        anchor = at_ops(self.ops(), self.cfg.mount)
        rows = {}
        for name, target in poses.items():
            self.arm.move(target)
            pts = self.rings()
            online = at_ops(self.ops(), self.cfg.mount)
            if max(map(abs, displacement(anchor, online))) > 0.45:
                raise ValueError("扫描期间底盘移动，请重试")
            rows[name] = dict(**self.pose(), centres=pts)
            if name == "PZ":
                self.arm.move(v)
        self.arm.move(v)
        scan = fit_ring_motion_scan(rows, view_pose=v, optics=lens)
        self.cfg.edit(doc=dict(hand_eye_scan=scan, hand_eye=None, hand_eye_reference=None))
        return dict(
            ppm=scan["ppm"],
            height_mm=scan["H_cam_mm"],
            cam_on_x=scan["cam_on_x"],
            rotation_rms_mm=scan["rot_rms_mm"],
            scale_rms_mm=scan["scale_rms_mm"],
        )

    def _scan(self):
        scan = self.cfg.hand_eye_scan
        validate_scan(scan, self.cfg)
        if scan.get("optics") != self.lens().document():
            raise ValueError("镜头标定已改变，请重新扫描")
        return scan

    def save_model(self, model, scan, **evidence):
        ref = dict(view_pose=scan["view_pose"], ring_centers_px=scan["ring_centers_px"], **evidence)
        self.cfg.edit(doc=dict(hand_eye=asdict(model), hand_eye_scan=scan, hand_eye_reference=ref))
        return dict(length_mm=model.L0_mm, rms_mm=model.rms_mm, h_eff_mm=scan.get("h_eff_mm"))

    def bind_ring(self, d):
        scan = self._scan()
        pos = self.pose()
        i = integer(d["ring"], 1, 3, "图像环序")
        model = solve_from_scan_and_ring(scan, i, pos["x"], pos["r"])
        return self.save_model(model, scan, aligned_ring=i)

    def centroid(self, scan, cid, *, calibrated=False):
        lens = self.lens()
        values = []
        z = self.pose()["z"]
        radius = 25.0 * lens.f / (scan["H_cam_mm"] + z - scan["view_pose"]["z"])
        # Near the optical axis a complete base can hide the distal cap.
        # In the independent verification pass the dual-height calibration
        # already determines its plane. Never use it for the first drop.
        plane = None
        if calibrated:
            h = self.cfg.work_z["ground_layer2_z"] - self.cfg.work_z["ground_layer1_z"]
            plane = FeaturePlane.from_scan(scan, top=h, view_delta=z - scan["view_pose"]["z"])

        def take(frame):
            hit = one_centroid(frame.bgr, cid, lens, radius, plane=plane, with_base=not calibrated)
            if hit is None:
                values.clear()
            else:
                values.append(hit)
            if len(values) == 5:
                points = np.array([p for _, p in values])
                if len({k for k, _ in values}) == 1 and max(np.ptp(points, axis=0)) <= 1.3:
                    return (np.median(points, axis=0).tolist(), values[0][0]), ""
                values.pop(0)
            return None, "需五帧唯一稳定的彩色圆台"

        return frame_after(self.cam, self.check, take, seconds=3.0)

    def single_drop(self, d):
        scan = self._scan()
        self.cam.set_mode("work")
        view = view_pose(self.cfg, "rings")
        low = checked("z", view["z"] - 35, self.cfg.limits)
        g = self.cfg.work_z["ground_layer1_z"]
        height = self.cfg.work_z["ground_layer2_z"] - g
        color = integer(d["color"], 0, 6, "物料颜色")
        if not grip_holding(self.check(), self.cfg):
            raise ValueError("先夹好单颗标定物料并确认抓稳")
        self.arm.loaded = True
        # X/R at physical release are observed, not reconstructed from pixels.
        target = dict(
            x=checked("x", d["x"], self.cfg.limits), r=checked("r", d["r"], self.cfg.limits), z=g
        )
        actual = self.arm.move(target)
        self.arm.grip("open")
        self.arm.move(view)
        high, cid = self.centroid(scan, color)
        high_z = self.pose()["z"]
        self.arm.move({"z": low}, axis="z")
        near, _ = self.centroid(scan, cid)
        low_z = self.pose()["z"]
        self.arm.move(view)
        proof = measure_parallax(
            scan, high[:2], near[:2], high_z, low_z, material_height_mm=height
        )
        base = measured_base(scan, proof, high[2:], near[2:])
        refined = dict(scan, h_eff_mm=proof["h_eff_mm"], parallax=proof, release_base=base)
        model = solve_from_scan_and_drop(
            refined, base["floor_px"], actual["x"], actual["r"], height, observation="floor"
        )
        return self.save_model(model, refined, release=actual, color=cid)

    def fine(self, d):
        """Six independent releases. Never fit to the verification set."""
        scan = self._scan()
        seed = scanned_model(self.cfg)
        ext = active(self.cfg)
        if ext.optics != scan["optics"]:
            raise ValueError("相机外参已过期")
        if grip_holding(self.check(), self.cfg):
            raise ValueError("精校前请空爪，将单颗物料放入指定槽")
        h = scan["h_eff_mm"]
        view = view_pose(self.cfg, "rings")
        slot = integer(d["slot"], 0, 2, "槽位")
        cid = integer(d["color"], 0, 6, "颜色")
        g = self.cfg.work_z["ground_layer1_z"]
        ref = at_ops(self.ops(), self.cfg.mount)

        def pass_once(model):
            samples = []
            for k in (1, 2, 3):
                self.arm.move(view)
                pts = ground_pixels(ext, self.rings(with_axes=True), image_order=True)
                x, r = model.inverse(*pts[k - 1], limits=self.cfg.limits)
                self.arm.load(slot)
                real = self.arm.move(dict(x=x, r=r, z=g))
                self.arm.grip("open")
                self.arm.move(view)
                pixel, _ = self.centroid(scan, cid, calibrated=True)
                sample = dict(
                    ring_id=k,
                    centroid_px=pixel,
                    target_px=pts[k - 1],
                    x_mm=real["x"],
                    r_deg=real["r"],
                )
                if max(map(abs, displacement(ref, at_ops(self.ops(), self.cfg.mount)))) > 0.55:
                    raise ValueError("精校期间底盘移动")
                error = drop_error(model, scan, sample, h)
                if error > 8.0:
                    raise ValueError("实放偏差过大，请检查物料与手眼")
                z = model.project(projected_ground(model, scan, pixel, h))
                x, r = model.inverse(z.real, z.imag, limits=self.cfg.limits)
                self.arm.move(dict(x=x, r=r, z=g))
                self.arm.grip("pick")
                self.arm.unload(slot)
                samples.append(sample)
            return samples

        fit = pass_once(seed)
        corrected, errors = fit_three_ring_drop(scan, seed, fit, h)
        validate = pass_once(corrected)
        residuals = [drop_error(corrected, scan, row, h) for row in validate]
        self.arm.fold()
        if max(residuals) > 2.0:
            raise ValueError(f"验放最大误差 {max(residuals):.3f} mm，保留原手眼")
        report = dict(
            train=fit,
            test=validate,
            fit_mm=errors,
            verification_mm=residuals,
            max_mm=max(residuals),
        )
        self.save_model(
            corrected,
            scan,
            turntable_model=asdict(seed),
            three_ring_drop=report,
            fine_binding=_binding(scan, asdict(corrected), asdict(seed)),
        )
        return dict(fit_mm=errors, verification_mm=residuals, max_mm=max(residuals))

    def capture_fix(self):
        self.at_view()
        before = self.ops()
        stamp = (
            before["ops_epoch_id"],
            before["scale_x_x10000"],
            before["scale_y_x10000"],
            self.cfg.mount,
            view_pose(self.cfg, "rings"),
            self.lens().document(),
        )
        if self.session.fixes and self.session.anchor != stamp:
            raise ValueError("原点、倍率、相机或观测位已变更，请清空四姿态")
        if len(self.session.fixes) >= 4:
            raise ValueError("已完成四姿态采集，请先解算或清空")
        pixels = self.rings()
        after = self.ops()
        pose = at_ops(after, self.cfg.mount)
        if (
            after["ops_epoch_id"] != before["ops_epoch_id"]
            or max(map(abs, displacement(at_ops(before, self.cfg.mount), pose))) > 0.5
        ):
            raise ValueError("曝光期间 OPS 移动或清零")
        self.session.anchor = stamp
        self.session.fixes.append(Fix(pose, pixels))
        return dict(fixes=len(self.session.fixes), pose=pose)

    def solve(self):
        if not self.session.anchor or self.session.anchor[-2:] != (
            view_pose(self.cfg, "rings"),
            self.lens().document(),
        ):
            raise ValueError("需要当前镜头与观测位的四姿态")
        ext = solve_extrinsic(
            self.session.fixes, view_pose(self.cfg, "rings"), image_order=True, optics=self.lens()
        )
        doc = ext.document(hand_eye=self.cfg.hand_eye, scan=self.cfg.hand_eye_scan)
        self.cfg.edit(doc=dict(camera_ops_extrinsic=doc))
        return dict(
            rms_mm=ext.rms_mm,
            max_mm=ext.max_mm,
            yaw_deg=ext.theta_cam_deg,
            rms_px=ext.pose_6d["rms_px"],
        )

    def extrinsic(self, stage):
        """Zero changes to the OPS origin. Return through P0 between the two yaw stops."""
        if grip_holding(self.ops(), self.cfg):
            raise ValueError("请先清空夹爪")
        dock = bind_dock(self.drive, self.cfg, self.route, stage)
        berth = point_pose(dock)
        # Leave space for the rotating footprint on the workcell side.
        start = body_target(berth, left_mm=20.0)
        self.session.fixes.clear()
        view = view_pose(self.cfg, "rings")
        for i, target in enumerate(
            (
                start,
                body_target(start, 40.0),
                start,
                body_target(start, yaw_deg=8.0),
                start,
                body_target(start, yaw_deg=-8.0),
                berth,
            )
        ):
            self.arm.fold()
            for attempt in range(3):
                delta = displacement(self.drive.aligned_pose(), target)
                try:
                    self.drive.nudge(*delta)
                    break
                except RuntimeError as exc:
                    if attempt == 2 or "轨迹异常 6 / 4" not in str(exc):
                        raise
                    self.link.wait(
                        lambda s: (self.arm.check(s) or True) and stationary(s),
                        1.5,
                        cancel=self.arm.cancel,
                    )
            if i in (0, 1, 3, 5):
                self.arm.move(view)
                self.capture_fix()
        self.arm.move(view)
        return self.solve()

    def calibrate_table(self, d):
        pose = view_pose(self.cfg, "turntable")
        self.arm.move(pose)
        self.cam.set_mode("work")
        detector = TurntableDetector(optics=self.lens())

        def process(frame):
            hit = detector.detect(frame.bgr)
            if not (hit.detected and hit.stable):
                return None, hit.detail
            return dict(
                rim_px=[float(hit.center_x_px), float(hit.center_y_px), float(hit.radius_px)],
                pitch_mm=bounded(d.get("pitch_mm", 200), 80, 300, "节圆直径"),
                pose=pose,
                fit_rms_px=float(hit.fit_rms_px),
            ), ""

        result = frame_after(self.cam, self.check, process, seconds=4.0)
        self.cfg.edit(doc=dict(turntable_calibration=result))
        return result

    def stacked(self):
        ext = active(self.cfg)
        profile = direct_axes(
            load_ring_cfg(self.cfg.paths.ring_station_path),
            self.cfg.camera_ops_extrinsic,
            FeaturePlane.from_workcell(self.cfg.doc),
        )
        self.arm.move(view_pose(self.cfg, "stacking"))
        ref = calibrate((self.image() for _ in range(6)), profile, optics=ext.lens)
        update_file(self.cfg.paths.station_align_path, {"stacking": ref}, replace_keys={"stacking"})
        return ref

    def try_table(self, d):
        """The test uses the exact match pick, with a single required color."""
        self._scan()
        if grip_holding(self.check(), self.cfg):
            raise ValueError("试抓要求空爪")
        slot = integer(d["slot"], 0, 2, "槽位")
        color = integer(d["color"], 1, 6, "颜色")
        self.cfg.tray_pose()
        self.cfg.slot(slot)
        self.cam.set_mode("index")
        try:
            self.arm.grip("open")
            result = PolarPick(self.arm, self.cam, emit=self.emit).pick(color, slot=slot)
            self.arm.unload(slot)
            self.arm.fold()
            return dict(target=result, slot=slot, color=color)
        finally:
            self.cam.set_mode("work")

    def _after_release(self, station, loc, k, color):
        # The target is a measured, complete pre-drop grid. Express it in
        # the release frame if the solver had to move the chassis.
        model = model_for(self.cfg)
        scan = self._scan()
        anchor = self.drive.aligned_pose()
        goal = transformed_uv(
            self.cfg,
            station.stage,
            k,
            station.nominal,
            loc.ground[k - 1],
            displacement(station.aligned, anchor),
        )
        station._view("rings")
        if self.arm.loaded or self.check()["grip_flags"] & 63 != 11:
            raise ValueError("实放后空爪未确认")
        plane = FeaturePlane.from_scan(
            scan, top=self.cfg.work_z["ground_layer2_z"] - self.cfg.work_z["ground_layer1_z"]
        )
        if plane is None:
            raise ValueError("缺少双高度视差标定")

        def take(frame):
            hits = measure_materials(frame.bgr, plane=plane, optics=station.ext.lens)
            nearby = []
            for item in hits:
                p = projected_ground(model, scan, (item.center_x, item.center_y), plane.effective)
                if abs(p - model.undistort(*goal)) <= 12.0 * model.ppm:
                    nearby.append(item)
            if len(nearby) != 1 or (color and nearby[0].color_id != color):
                raise ValueError("已放料，回拍未见目标环上唯一匹配的实物，请人工复核")
            item = nearby[0]
            cap = item.top_circle
            if item.color_id == 5:
                from r1_vision.frustum import black_cap

                cap = black_cap(frame.bgr, station.ext.lens, plane, cap)
            if not cap or not 0.0 <= cap.rms < 0.55:
                raise ValueError("回拍顶圆拟合不可靠")
            result = release_residual(
                model, station.ext, scan, goal, cap.feature, plane.effective, trim_for(self.cfg, k)
            )
            result.update(exposure_ns=frame.exposure_ns, color=item.color_id, rms_px=cap.rms)
            return result, ""

        result = frame_after(self.cam, station._stopped, take)
        dx, dy, da = displacement(anchor, self.drive.aligned_pose())
        if math.hypot(dx, dy) > 0.25 or abs(da) > 0.06:
            raise ValueError("实放后底盘位移，舍弃本次回拍")
        return result

    def apply_release(self, d):
        entry = self.session.release
        if not entry or d.get("token") != entry[0]:
            raise ValueError("请先完成本次实放回拍，建议只能应用一次")
        token, arm, doc, race, k, suggestion = entry
        if (self.cfg.arm, self.cfg.doc, self.cfg.race) != (arm, doc, race):
            raise ValueError("回拍后标定发生变化，请重新试放")
        self.check()
        result = self.cfg.edit(doc=dict(ring_trim={str(k): suggestion}))
        self.session.release = None
        return dict(ring=k, ring_trim=result.ring_trim)

    def trial(self, d, pick, *, measure=False):
        stage = d["stage"]
        self.session.release = None
        if measure and (stage not in ("ROUGH_1", "STORAGE_1") or pick):
            raise ValueError("回拍学习只用于一层实放")
        color = integer(d.get("color", 0), 0, 6, "物料颜色")
        if grip_holding(self.ops(), self.cfg):
            raise ValueError("试抓或试放前要求空爪")
        k = integer(d["ring"], 1, 3, "环号")
        slot = integer(d["slot"], 0, 2, "槽位")
        self.cfg.slot(slot)
        self.cfg.tray_pose()
        self._scan()
        dock = bind_dock(self.drive, self.cfg, self.route, stage)
        station = Station(self.work, stage, dock)
        if pick and station.stacked:
            raise ValueError("单环试抓请选择一层")
        loc = station.register(require_complete=measure)
        if pick:
            self.arm.grip("open")
            scan = self._scan()
            top = self.cfg.work_z["ground_layer2_z"] - self.cfg.work_z["ground_layer1_z"]
            plane = FeaturePlane.from_scan(scan, top=top)
            color = integer(d.get("color", 0), 0, 6, "颜色")
            model = model_for(self.cfg)

            def seek(frame):
                hits = measure_materials(frame.bgr, plane=plane, optics=station.ext.lens)
                points = []
                for it in hits:
                    if color and it.color_id != color:
                        continue
                    p = projected_ground(model, scan, (it.center_x, it.center_y), plane.effective)
                    if abs(p - model.undistort(*loc.ground[k - 1])) <= 10 * model.ppm:
                        points.append(model.project(p))
                return (points[0] if len(points) == 1 else None), "目标环上没有唯一匹配的顶圆"

            point = frame_after(self.cam, self.check, seek)
            measured = list(loc.ground)
            measured[k - 1] = (point.real, point.imag)
            station._set_targets(tuple(measured), loc.true_pose)
        target = station.target(k)
        if pick:
            self.arm.move(target)
            self.arm.grip("pick")
            self.arm.unload(slot)
        else:
            self.arm.load(slot)
            self.arm.place(target)
            self.arm.grip("open")
        result = dict(slot=slot, ring=k, target=target)
        if measure:
            result.update(self._after_release(station, loc, k, color))
        station.restore()
        self.arm.fold()
        if measure:
            token = secrets.token_urlsafe(16)
            result["token"] = token
            self.session.release = (
                token,
                self.cfg.arm,
                self.cfg.doc,
                self.cfg.race,
                k,
                dict(result["suggested"]),
            )
        return result
