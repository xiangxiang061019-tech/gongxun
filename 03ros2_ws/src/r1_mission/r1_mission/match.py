"""One competition workflow. The offline plant plugs into exactly these eight visits."""

from __future__ import annotations
from concurrent.futures import ThreadPoolExecutor, wait
import math
import threading
import numpy as np
from r1_vision.turntable_detect import TurntableDetector
from .spline import STAGES, FLY
from .recorder import recorded
from .toppra import solve
from .drive import BRAKE_FOR_QR, MAX_NUDGE_MM
from .race_preflight import stationary
from .route import at_qr_view
from .actuators import ready
from .settings import centi
from .camera_ops_extrinsic import active
from r1_base.link import bits
from .polar_pick import PolarPick, out_of_order, camera_pose
from .stations import Station, frame_after
from .station_calibration import view_pose


def approach_gate(leg, stage):
    """Allow staging on the station side of the final 400 mm passage.

    All four Bézier controls bound each future span, including the heading.
    A crossing span is eligible only in the outgoing direction. The 202 mm
    disk is sufficient for every footprint heading. On a near-cardinal
    approach, use the sharper projection bound from the control hull.
    """
    if stage.startswith("RAW"):
        axis, direction, edge = 0, 1, 1850.0
    elif stage.startswith("ROUGH"):
        axis, direction, edge = 0, -1, 550.0
    elif stage.startswith("STORAGE"):
        axis, direction, edge = 1, 1, 1850.0
    else:
        return lambda i, x, y, w: False
    limits = {}
    for i in reversed(range(len(leg.segments))):
        net = leg.segments[i].curve.wire().controls()
        u = [direction * (q[axis] - edge) for q in net]

        def extent(a):
            if axis:
                a += math.pi / 2
            return 145 * abs(math.cos(a)) + 140 * abs(math.sin(a))

        angles = [q[2] for q in net]
        half = 0.5 * (max(angles) - min(angles))
        radius = min(202.0, extent(min(angles) + half) + 202.0 * half)
        if min(u) > radius + 2.0:
            limits[i] = radius
        else:
            if all(y >= x - 1.0e-4 for x, y in zip(u, u[1:])):
                limits[i] = radius
            break

    def clear(i, x, y, w):
        return i in limits and direction * ((x, y)[axis] - edge) > max(limits[i], extent(w)) + 2.0

    return clear


class Workcell:
    def __init__(self, drive, arm, main, qr_camera, qr, emit):
        self.drive, self.arm = drive, arm
        self.main, self.qr_camera, self.qr = main, qr_camera, qr
        self.emit = emit
        self.vote = None
        self.decoder = None
        self.decoder_stop = threading.Event()
        self.rescan = False
        self.route = None
        self.recorder = None
        self.profiles = ThreadPoolExecutor(max_workers=2, thread_name_prefix="r1-camera-profile")

    def _listen(self):
        if self.decoder is not None and self.decoder.is_alive():
            return
        # Several arrival reports may follow a completed two-frame vote.
        if self.decoder_stop.is_set() or self.arm.cancel.is_set() or (
            self.vote is not None and not isinstance(self.vote, BaseException)
        ):
            return
        fly = getattr(self, "_fly_listen", False)

        class Stop:
            def is_set(inner):
                return self.decoder_stop.is_set() or self.arm.cancel.is_set()

        def vote():
            try:
                # Never switch to 28 ms long exposure mid-motion during fly-by;
                # allow extra timeout at 0.5x speed scale so the camera stays awake.
                if fly and getattr(self.qr, "supports_flyby_options", False):
                    result = self.qr.scan(
                        self.qr_camera, Stop(), timeout=12.0, allow_retry=False
                    )
                else:
                    result = self.qr.scan(self.qr_camera, Stop())
                if not self.decoder_stop.is_set():
                    self.vote = result
            except Exception as exc:
                if not self.decoder_stop.is_set():
                    self.vote = exc

        self.decoder = threading.Thread(target=vote, name="r1-qr", daemon=True)
        self.decoder.start()

    def _join_vote(self, seconds):
        if self.decoder:
            self.decoder.join(seconds)
            if self.decoder.is_alive():
                raise TimeoutError("扫码解码器无响应")
            self.decoder = None

    def _prepare(self, stage):
        if stage == "RETURN_TO_START":
            return
        cfg = self.arm.cfg
        raw = stage.startswith("RAW")
        layer = "turntable" if raw else ("stacking" if stage == "STORAGE_2" else "rings")
        target = view_pose(cfg, layer)
        if target["x"] > 5.0 or target["z"] < cfg.r_safe_z:
            return
        self.arm.complete_fold()
        # The observer also watches the actual travel envelope at 50 Hz.
        if raw:
            self.arm.grip("open")
        cur = self.arm.check()
        if abs(cur["z_cmm"] - centi(target["z"])) > 35:
            self.arm.move({"z": target["z"]}, axis="z")
        if abs(cur["r_cdeg"] - centi(target["r"])) > 30:
            self.arm.move({"r": target["r"]}, axis="r")

    def arrive(self, leg, first):
        if not first:
            self.drive.begin(leg)
        fly = leg.stage == FLY
        stage = "RAW_PICK_1" if fly else leg.stage
        mode = "index" if stage.startswith("RAW") else "work"
        change = self.profiles.submit(self.main.set_mode, mode)
        prepare = None
        crossed = False
        braked = False
        qr = self.route.points[1] if first and self.route else None
        sign = 1 if fly and leg.segments[0].curve.a[0] < qr[0] else -1
        cleared = approach_gate(leg, stage)
        crossing_vote = None

        def observe(state):
            nonlocal crossed, braked, prepare, crossing_vote
            self.arm.check(state)
            if self.recorder:
                self.arm.observe_fold(state)
            cfg = self.arm.cfg
            if not -50 <= state["x_cmm"] <= 500 or state["z_cmm"] < centi(cfg.r_safe_z):
                raise RuntimeError("行驶期间机械臂离开行车包络")
            if prepare is not None and prepare.done():
                prepare.result()
            x, y, yaw = self.drive.pose(state)
            if first and not crossed and qr:
                if (
                    not cfg.qr_override
                    and math.hypot(x - qr[0], y - qr[1]) <= 450.0
                    and (fly or at_qr_view(cfg, state))
                ):
                    self._fly_listen = fly
                    self._listen()
                if fly and sign * (x - qr[0]) >= 0.0:
                    crossed = True
                    self.decoder_stop.set()
                    if cfg.qr_override:
                        self.qr.inject(cfg.qr_override, manual=False)
                    crossing_vote = self.qr.cross(self.drive.run_id)
                    if self.recorder:
                        self.recorder.event(
                            "qr", flyby=True, locked=crossing_vote is not None, x_mm=x, y_mm=y
                        )
                        if crossing_vote is not None:
                            self.recorder.stage("RAW_PICK_1")
                    if crossing_vote is None:
                        braked = True
                        return BRAKE_FOR_QR
            # Keep UART3 dedicated to the 4 wheel drives while moving; arm
            # moves to the station view pose immediately after the chassis stops.

        try:
            final = self.drive.finish(observe)
            if fly:
                self._join_vote(1.0)
                # Only the latched centre snapshot may authorize a fly-through.
                self.vote = crossing_vote
                if not crossed:
                    raise RuntimeError("未收到二维码板中心通过反馈")
            change.result(timeout=2.0)
            if prepare is not None:
                prepare.result(timeout=9.0)
            self.arm.complete_fold()
            settled = self.arm.check()
            if final is not None and (
                not stationary(settled)
                or any(not ready(settled, k) for k in "zxr")
                or settled["sys_flags"] & bits("ARCH_ACT")
            ):
                try:
                    settled = self.arm.link.wait(
                        lambda row: stationary(row)
                        and all(ready(row, k) for k in "zxr")
                        and not (row["sys_flags"] & bits("ARCH_ACT")),
                        0.45,
                        cancel=self.arm.cancel,
                    )
                    self.arm.check(settled)
                except TimeoutError:
                    raise RuntimeError("车体或机械臂尚未静止") from None
            if braked:
                self.drive.center_qr(qr, field=self.drive.field)
                self.rescan = True
            return fly and not braked
        except BaseException:
            self.arm.cancel.set()
            self.decoder_stop.set()
            if self.decoder:
                self.decoder.join(1.0)
            tasks = [t for t in (change, prepare) if t is not None]
            for t in tasks:
                t.cancel()
            wait(tasks, timeout=1.0)
            raise

    @recorded("wait")
    def scan(self):
        self._join_vote(5.0)
        if self.vote is not None and not isinstance(self.vote, BaseException):
            return self.vote
        if self.arm.cfg.qr_override:
            if not stationary(self.drive._wait_stationary(0.50)):
                raise RuntimeError("扫码位自动下发前底盘未停稳")
            return self.qr.inject(self.arm.cfg.qr_override, manual=False)
        self.arm.move(view_pose(self.arm.cfg, "qr"))
        if not stationary(self.drive._wait_stationary(0.50)):
            raise RuntimeError("静止复扫前底盘未停稳")
        # No reuse of an unconfirmed first vote. A fully obscured code must
        # time out with the robot held, never manufacture a batch.
        return self.qr.scan(
            self.qr_camera, self.arm.cancel, retry_now=self.rescan or self.vote is not None
        )

    def resume_raw(self, leg):
        return self.adapt_leg(leg, self.route.points[2])

    def adapt_leg(self, leg, target):
        pose = self.drive.pose()
        start = leg.segments[0].curve.a
        start_yaw = leg.segments[0].curve.yaw
        yaw_err = math.atan2(math.sin(pose[2] - start_yaw), math.cos(pose[2] - start_yaw))
        if math.dist(pose[:2], start) <= 15.0 and abs(yaw_err) <= 0.05:
            return leg
        # Rebuild the leg from actual rest (e.g. after turntable alignment or
        # station registration) so F429 never rejects >80 mm start offset.
        return solve(self.drive.field, pose, target, leg.stage, leg.scale)

    def _align_turntable(self):
        cfg = self.arm.cfg
        cal = cfg.doc.get("turntable_calibration") or {}
        rim_ref = cal.get("rim_px")
        if not rim_ref or len(rim_ref) < 2 or not self.drive.transform:
            return
        ext = active(cfg)
        cal_pose = cal.get("pose") or vars(cfg.turntable_view)
        view_cal = {
            "z": float(cal_pose.get("z", cfg.turntable_view.z)),
            "x": float(cal_pose.get("x", cfg.turntable_view.x)),
            "r": float(cal_pose.get("r", cfg.turntable_view.r)),
        }
        view_x0 = {"z": view_cal["z"], "x": 2.5, "r": view_cal["r"]}
        cal_cam = camera_pose(cfg, view_cal)
        diam = float((self.drive.field.layout.get("turntable") or {}).get("diameter_mm", 300.0))
        ppm_surf = (
            float(rim_ref[2]) / (0.5 * diam)
            if len(rim_ref) >= 3 and float(rim_ref[2]) > 50.0 and diam > 50.0
            else cal_cam.feature.focal / cal_cam.feature.depth
        )
        p_ref = ext.lens.point(complex(float(rim_ref[0]), float(rim_ref[1])))
        prior = (
            [float(rim_ref[0]), float(rim_ref[1]), float(rim_ref[2])]
            if len(rim_ref) >= 3
            else None
        )
        rim_center = None
        for _ in range(2):
            self.arm.move(view_cal)
            detector = TurntableDetector(prior=prior, optics=ext.lens)
            try:
                hit = frame_after(
                    self.main,
                    self.arm.check,
                    lambda frame: (
                        (h, "")
                        if (h := detector.detect(frame.bgr)).detected
                        and (
                            h.stable
                            or (
                                h.visible_arc_deg >= 95.0
                                and h.fit_rms_px <= 2.5
                                and h.confidence >= 0.72
                            )
                        )
                        else (None, h.detail or "检测转盘中")
                    ),
                    seconds=2.5,
                )
            except TimeoutError:
                break
            p_obs = ext.lens.point(complex(hit.center_x_px, hit.center_y_px))
            dz = (p_obs - p_ref) / ppm_surf
            dfwd = ext.rot_2x2[0][0] * dz.real + ext.rot_2x2[0][1] * dz.imag
            # Keep ~10 mm extra standoff from the turntable rim so a 6-o'clock stop
            # always lands comfortably inside X >= +8 mm instead of near X = 0 mm.
            dleft = ext.rot_2x2[1][0] * dz.real + ext.rot_2x2[1][1] * dz.imag + 10.0
            dist = math.hypot(dfwd, dleft)
            if self.recorder:
                self.recorder.event(
                    "table",
                    action="align",
                    dfwd_mm=round(dfwd, 2),
                    dleft_mm=round(dleft, 2),
                    cx=round(hit.center_x_px, 1),
                    cy=round(hit.center_y_px, 1),
                )
            if dist <= 6.0:
                rim_center = (hit.center_x_px, hit.center_y_px)
                break
            if dist > MAX_NUDGE_MM - 5.0:
                k = (MAX_NUDGE_MM - 5.0) / dist
                dfwd *= k
                dleft *= k
            # Retract X into the travel envelope before nudging the chassis.
            if view_cal["x"] > 5.0:
                self.arm.move(view_x0)
            moved = False
            for s in (1.0, 0.85, 0.7, 0.55, 0.4, 0.25, 0.1, 0.0):
                dl = dleft * s
                if math.hypot(dfwd, dl) <= 6.0:
                    continue
                try:
                    self.drive.nudge(dfwd, dl)
                    moved = True
                    break
                except (RuntimeError, ValueError):
                    continue
            if not moved:
                break
        return rim_center

    def raw(self, batch):
        self.arm.grip("open")
        rim_center = self._align_turntable()
        return PolarPick(self.arm, self.main, emit=self.emit, indexed=False, rim_center=rim_center)

    def station(self, stage, nominal):
        return Station(self, stage, nominal)

    def depart(self, next_leg=None):
        preload = None
        if next_leg is not None and not self.arm.cfg.x_backlash_mm:
            def _try_preload():
                try:
                    self.drive.preload(next_leg)
                except RuntimeError:
                    if self.arm.cancel.is_set():
                        raise
            preload = _try_preload
        try:
            self.arm.fold(handoff=True, preload=preload)
            if self.drive.travel_ready()["x_cmm"] > 500 or self.arm.loaded:
                raise RuntimeError("离站时机械臂未收回或仍有物料")
        except BaseException:
            self.drive.abort()
            raise


def ordered_colors(batch, rings):
    return tuple(batch.colors[rings.index(k)] for k in (1, 2, 3))


class Match:
    """Every update follows measured contact and release. Trays are zero based."""

    def __init__(self, work, run_id, report):
        self.work, self.arm, self.report = work, work.arm, report
        self.run_id = run_id
        self.done = 0
        self.tray = [None] * 3
        self.colors = []
        self.task = None

    def progress(self, action, batch=None, i=0, ring=0, *, complete=False):
        if complete:
            self.done += 1
        self.report(
            dict(
                run_id=self.run_id,
                stage=self.stage,
                batch=batch.batch_index if batch else 0,
                item=i + 1 if batch else 0,
                color_id=batch.colors[i] if batch else 0,
                ring=ring,
                operation=action,
                completed=self.done,
                total=24,
            )
        )

    def raw(self, batch):
        if any(self.tray):
            raise RuntimeError("转盘取料前托盘未清空")
        table = self.work.raw(batch)
        taken = []
        for i, cid in enumerate(batch.colors):
            self.progress("锁定转盘", batch, i)
            table.pick(cid, slot=i)
            if not self.arm.loaded:
                raise RuntimeError("转盘夹持未确认")
            taken.append(cid)
            if out_of_order(batch, taken):
                raise RuntimeError("取料顺序异常")
            self.arm.unload(i)
            self.tray[i] = cid
            self.colors.append(cid)
            self.progress("已入托盘", batch, i, complete=True)

    def fixed(self, batch, nominal):
        rough = self.stage.startswith("ROUGH")
        stack = not rough and batch.stacked
        rings = batch.rough_rings if rough else batch.storage_rings
        if tuple(self.tray) != batch.colors:
            raise RuntimeError("托盘与任务码顺序不一致")
        station = self.work.station(self.stage, nominal)
        expected = ordered_colors(batch, rings)
        self.progress("复核底料" if stack else "三环定位")
        station.register(expected if stack else ())
        tray_r = self.arm.cfg.tray_pose()["r"]
        for i, k in enumerate(rings):
            self.progress("二层码放" if stack else "放入圆环", batch, i, k)
            target = station.target(k, r_hint=tray_r)
            self.arm.load(i)
            self.tray[i] = None
            self.arm.place(target, next_slot=i + 1 if i < 2 else None)
            self.arm.grip("open")
            self.progress("已放置", batch, i, k, complete=True)
        if rough:
            self.progress("复测加工物料")
            station.reobserve(expected)
            for i, k in enumerate(rings):
                self.progress("加工区取回", batch, i, k)
                target = station.target(k, r_hint=90.0)
                self.arm.move(target, slot=i if i else None, prestage=bool(i))
                self.arm.grip("pick")
                self.arm.unload(i)
                self.tray[i] = batch.colors[i]
                self.progress("已取回", batch, i, k, complete=True)
        station.restore(r_hint=0.0)

    def execute(self, route):
        if tuple(leg.stage for leg in route.legs) != STAGES:
            raise ValueError("路线工位不完整")
        work = self.work
        work.route = route
        launch = getattr(getattr(work, "drive", None), "launch_leg", None) or route.legs[0]
        flew = False
        pending_leg = None
        for index, leg in enumerate(route.legs):
            if pending_leg is not None:
                leg, pending_leg = pending_leg, None
            self.stage = leg.stage
            if getattr(work, "recorder", None):
                work.recorder.stage(leg.stage)
            self.progress("行驶")
            if not index:
                flew = work.arrive(launch, True)
            elif index != 1 or not flew:
                if index == 1 and launch.stage == FLY:
                    leg = work.resume_raw(leg)
                work.arrive(leg, False)
            if self.stage == "RETURN_TO_START":
                break
            if self.stage == "QR_SCAN":
                self.progress("扫码")
                self.task = self.work.scan()
                if flew:
                    continue
            else:
                batch = self.task.batch1 if self.stage.endswith("_1") else self.task.batch2
                if self.stage.startswith("RAW"):
                    self.raw(batch)
                else:
                    self.fixed(batch, route.points[index + 1])
            if index and index + 1 < len(route.legs):
                pending_leg = work.adapt_leg(route.legs[index + 1], route.points[index + 2])
            self.work.depart(pending_leg)
        want = self.task.batch1.colors + self.task.batch2.colors
        if self.done != 24 or tuple(self.colors) != want or any(self.tray) or self.arm.loaded:
            raise RuntimeError("比赛物料记录与任务不一致")
        self.progress("完成")
        return self.task.raw_code
