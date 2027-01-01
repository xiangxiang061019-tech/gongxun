"""Single activity owner. ROS, commissioning and physical button share this state."""

from __future__ import annotations
from dataclasses import asdict
import threading
import time
import math

from r1_base.protocol import pack
from r1_base.link import bits
from r1_vision.qr import QrEngine
from .actuators import Arm, ready, grip_holding
from .arm_limits import near_endpoint
from .calibration import Session
from .commission import dispatch
from .drive import Drive, sync, guard
from .field_layout import load_layout, save_layout, revision, default_layout
from .match import Match, Workcell
from .race_preflight import inspect, fault, stationary
from .route import preview, at_qr_view
from .recorder import Run, Writer
from pathlib import Path
from .settings import Settings, Paths, limits_from, centi
from .workcell_config import read_doc, update_file


class Busy(RuntimeError):
    pass


class Supervisor:
    def __init__(self, link, cameras, emit, paths=Paths()):
        self.link, self.cameras, self.emit, self.paths = link, cameras, emit, paths
        self.owner = threading.Lock()
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.halt = threading.Event()
        self.drive = Drive(link, self.cancel)
        self.session = Session()
        # Isolated fixtures use the same archive layout under their sandbox.
        root = None if paths.root == Path.home() / ".config" else paths.root / "r1_runs"
        self.logs = Writer(root)
        self.compensation = {}
        self.run_id = int(read_doc(paths.root / "r1_mission/run.json").get("run_id", 0))
        self.qr = QrEngine(self.run_id, publish=lambda value: emit("task_code", asdict(value)))
        self.running = False
        self.activity = ""
        self.start_ns = self.end_ns = 0
        self.stage = ""
        self.phase = "待机"
        self.detail = "等待串口和相机"
        self.progress = {}
        self.report = {}
        self.start_error = ""
        self.ready_session = None
        self.route = None
        self.route_error = ""
        self.plans = {}
        self.workers = []
        try:
            race = read_doc(paths.race)
            self.route = self._preview(
                load_layout(paths.field), race.get("zone", 1), race.get("speed_scale", 1.0)
            )
        except Exception as exc:
            self.route_error = str(exc)
            self.detail = self.route_error

    def _preview(self, layout, zone, scale):
        if type(zone) != int or type(scale) not in (int, float) or not 0.5 <= scale <= 1.000001:
            raise ValueError("启停区或档位不合法")
        scale = round(scale, 4)
        option = read_doc(self.paths.race).get("flyby_qr", True)
        key = revision(layout), zone, scale, option
        if key not in self.plans:
            route = preview(layout, zone, scale, flyby_qr=option)
            if len(self.plans) >= 8:
                del self.plans[next(iter(self.plans))]
            self.plans[key] = route
        return self.plans[key]

    def _enter(self, name):
        with self.lock:
            if self.halt.is_set() or not self.owner.acquire(False):
                raise Busy("已有操作正在执行 · " + self.activity)
            self.activity = name
            self.cancel.clear()

    def _leave(self):
        with self.lock:
            self.activity = ""
            self.owner.release()

    def select(self, zone, speed):
        self._enter("zone")
        try:
            r = self._preview(load_layout(self.paths.field), zone, speed)
            update_file(self.paths.race, dict(zone=r.zone, speed_scale=r.scale))
            self.route = r
            self.route_error = ""
            self.detail = "预览路线已更新"
            return r.key
        finally:
            self._leave()

    def layout(self, layout):
        r = self.route
        updated = self._preview(layout, r.zone if r else 1, r.scale if r else 1.0)
        save_layout(updated.field.layout, self.paths.field)
        self.route = updated
        self.route_error = ""
        self.drive.transform = None
        return dict(route_revision=updated.key)

    def flyby(self, cfg, enabled):
        r = self.route
        changed = preview(r.field.layout, r.zone, r.scale, flyby_qr=enabled)
        cfg.edit(race=dict(flyby_qr=enabled))
        self.route = changed
        self.route_error = ""
        self.plans.clear()
        return dict(
            route_revision=changed.key,
            flyby_qr=enabled,
            ready=changed.flyby is not None,
            reason=changed.document["qr_fallback"]["reason"],
        )

    def work(self, cfg):
        self.drive.cfg = cfg
        arm = Arm(self.link, cfg, self.cancel)
        arm.compensation = self.compensation
        return Workcell(
            self.drive,
            arm,
            self.cameras["main"],
            self.cameras["qr"],
            self.qr,
            self.emit,
        )

    def diagnostics(self, *, verify=False):
        rows = {}
        for k, cam in self.cameras.items():
            try:
                rows[k] = cam.diagnostics(verify=verify)
            except Exception as exc:
                rows[k] = dict(error=str(exc))
        return rows

    def config(self):
        try:
            cfg = Settings(self.paths)
            values = cfg.display()
        except Exception as exc:
            # Keep the editor available for out-of-range files from other firmware.
            values = dict(
                problems={"config": str(exc)},
                limits=limits_from({}),
                views={},
                work_z={},
                tray={},
                gripper={},
            )
        return dict(
            config=values,
            cameras=self.diagnostics(),
            preflight=self.report,
            session=self.session.counts(),
            route_error=self.route_error,
            metrics=self.drive.metrics,
            activity=self.activity,
            link_error=self.link.error,
            connected=bool(self.link.ready and self.ready_session == self.link.session),
            unmatched=self.link.unmatched,
        )

    def preflight(self, cfg):
        self.report = inspect(self.link, cfg, self.diagnostics(verify=True))
        return self.report

    def control(self, op, params=None):
        self._enter(op)
        try:
            result = dispatch(self, op, params or {})
            if op not in ("preflight", "rings", "qr_scan"):
                self.report = {}
            if op in ("rotate", "limits", "prepare", "home"):
                self.ready_session = self.link.session
            if op in ("home", "reset", "clear_fault"):
                self.compensation.clear()
            if op == "reset":
                self.ready_session = None
            self.detail = "操作完成"
            return result
        except Exception as exc:
            self.detail = str(exc)
            self._halt_moving()
            raise
        finally:
            self._leave()

    def status(self):
        with self.lock:
            route = self.route
            now = time.monotonic_ns() if self.running else self.end_ns
            pose = None
            try:
                pose = self.drive.pose()
            except (ConnectionError, RuntimeError):
                pass
            x, y, yaw = pose or (0.0, 0.0, 0.0)
            return dict(
                run_id=self.run_id,
                phase=self.phase,
                stage=self.stage,
                detail=self.detail,
                zone=route.zone if route else 0,
                speed_scale=route.scale if route else 1.0,
                elapsed_s=max(0.0, (now - self.start_ns) * 1.0e-9) if self.start_ns else 0.0,
                running=self.running,
                pose_valid=pose is not None,
                x_mm=x,
                y_mm=y,
                yaw_rad=yaw,
                route_revision=route.key if route else "",
            )

    def route_doc(self):
        r = self.route
        if r:
            return dict(route=r.document)
        try:
            layout = load_layout(self.paths.field)
        except Exception:
            layout = default_layout()
        try:
            fly = read_doc(self.paths.race).get("flyby_qr", True)
        except (ValueError, OSError):
            fly = True
        return dict(
            route=dict(
                layout=layout, legs=[], solids=[], points=[], route_revision="", flyby_qr=fly
            ),
            message=self.route_error,
        )

    def reserve(self, zone, speed, key, origin, stamp=0):
        self._enter("mission")
        try:
            if origin not in ("web", "kiosk", "pd1", "ros"):
                raise ValueError("发车来源无效")
            r = self.route
            if (
                not r
                or key != r.key
                or zone != r.zone
                or not math.isclose(speed, r.scale, abs_tol=1.0e-5)
            ):
                raise ValueError("路线已变更，请刷新预览")
            if not self.link.ready or self.ready_session != self.link.session:
                raise RuntimeError("等待连线及限位回读")
            if read_doc(self.paths.race).get("flyby_qr", True) != r.document["flyby_qr"]:
                raise RuntimeError("飞越开关已修改，请刷新预览")
            if revision(load_layout(self.paths.field)) != revision(r.field.layout):
                raise RuntimeError("磁盘场地已修改，请重新生成预览")
            now = time.monotonic_ns()
            if stamp and not 0 <= now - stamp < 500_000_000:
                raise ValueError("已失效的发车请求")
            with self.lock:
                self.phase = "准备"
                self.stage = ""
                self.running = True
                self.start_ns = stamp or now
                self.end_ns = 0
                self.detail = "正在核验六项体检"
                self.start_error = ""
            self.emit("mission", self.status())
        except BaseException as exc:
            self.start_error = str(exc)
            self.detail = self.start_error
            self.running = False
            self._leave()
            raise

    def _bound(self, n):
        self.run_id = n
        self.phase = "比赛中"
        self.detail = "新原点和路线已绑定"
        self.progress = dict(
            run_id=n,
            stage="",
            batch=0,
            item=0,
            color_id=0,
            ring=0,
            operation="绑定原点",
            completed=0,
            total=24,
        )
        self.emit("mission", self.status())
        self.emit("progress", self.progress)

    def _prepare_for_race(self, cfg):
        """Auto-home, fold to travel, open gripper and zero tray before preflight."""
        s = self.link.fresh()
        if fault(s) or not stationary(s):
            return
        if s["grip_flags"] & 32 or grip_holding(s, cfg):
            raise RuntimeError("发车时夹爪内仍有物料")
        need_home = any(not ready(s, k) for k in "zxr")
        qr_prepared = cfg.flyby_qr and at_qr_view(cfg, s)
        need_fold = (
            need_home
            or bool(s["sys_flags"] & bits("ARCH_ACT"))
            or not -50 <= s["x_cmm"] <= 500
            or s["z_cmm"] < centi(cfg.r_safe_z)
            or s["z_cmm"] > centi(cfg.z_max) + 30
            or (
                cfg.travel is not None
                and not qr_prepared
                and not near_endpoint(cfg, "r", cfg.travel.r, s["r_cdeg"], 50)
            )
        )
        has_grip = all(cfg.servo.get(k + "_raw") is not None for k in ("closed", "center", "open"))
        need_grip = has_grip and (
            s["grip_flags"] & 31 != 11 or abs(s["grip_pos"] - cfg.grip()[2]) > 45
        )
        tray_pos0 = cfg.tray.get("slot_positions", {}).get("0")
        need_tray = tray_pos0 is not None and (
            s["tray_flags"] & 31 != 11
            or s["tray_age_10ms"] > 5
            or abs(s["tray_pos"] - int(tray_pos0)) > 45
        )
        if not (need_home or need_fold or need_grip or need_tray):
            return
        arm = self.work(cfg).arm
        if need_home:
            self.detail = "发车前自动机械臂回零"
            self.emit("mission", self.status())
            arm.home()
            self.ready_session = self.link.session
            self.compensation.clear()
        elif need_fold:
            self.detail = "发车前自动收回至行车位"
            self.emit("mission", self.status())
            arm.fold()
        if has_grip and (need_grip or need_home):
            self.detail = "发车前自动张开夹爪"
            self.emit("mission", self.status())
            arm.grip("open")
        if tray_pos0 is not None and (need_tray or need_home):
            self.detail = "发车前自动托盘归位"
            self.emit("mission", self.status())
            arm.tray(0)
        self.detail = "正在核验六项体检"
        self.emit("mission", self.status())

    def race(self, feedback):
        if not self.running or not self.owner.locked():
            raise RuntimeError("未保留比赛执行权")
        work = None
        log = Run(self.logs, self.route.key, self.start_ns, clock=time.monotonic_ns)
        succeeded = False
        try:
            cfg = Settings(self.paths)
            self._prepare_for_race(cfg)
            report = self.preflight(cfg)
            if not report["ok"]:
                raise RuntimeError(
                    " · ".join(item["detail"] for item in report["checks"] if not item["ok"])
                )
            work = self.work(cfg)
            work.recorder = work.arm.recorder = self.drive.recorder = log
            work.profiles.submit(lambda: None).result(timeout=1.0)

            def bound(n):
                log.run_id = n
                self._bound(n)

            launch_ns = time.monotonic_ns()
            with self.lock:
                self.start_ns = launch_ns
            self.drive.start(cfg, self.route, self.qr, origin_ns=launch_ns, on_bound=bound)

            def progress(row):
                self.progress = row
                self.stage = row["stage"]
                self.detail = row["operation"]
                self.emit("mission", self.status())
                self.emit("progress", row)
                feedback(row)

            task = Match(work, self.run_id, progress).execute(self.route)
            if self.cancel.is_set():
                raise InterruptedError("已中止")
            self.phase = "已完成"
            succeeded = True
            self.detail = task + " · 已返回启停区"
            return True, self.detail
        except Exception as exc:
            self.phase = "已停止" if self.cancel.is_set() else "未通过"
            self.detail = self.start_error or str(exc)
            self.cancel.set()
            self._halt_moving()
            return False, self.detail
        finally:
            if self.drive.prepared:
                try:
                    self.drive.abort()
                except OSError:
                    self.cancel.set()
            self.drive.recorder = None
            try:
                frame = getattr(self.cameras.get("main"), "last_jpeg", None)
                log.finish(succeeded, self.detail, frame)
            except Exception as exc:
                self.logs.error = str(exc)
            if work is not None:
                work.profiles.shutdown(wait=False, cancel_futures=True)
            with self.lock:
                self.running = False
                self.end_ns = time.monotonic_ns()
            try:
                self.emit("mission", self.status())
            finally:
                self._leave()

    def _halt_moving(self):
        s = self.link.state or {}
        if (
            self.drive.active
            or s.get("traj_state") == 3
            or s.get("sys_flags", 0) & bits("ARCH_ACT")
            or any(s.get(k + "_stat", 0) & 32 for k in "zxr")
        ):
            try:
                self.stop(self.detail or "动作异常")
            except OSError:
                self.cancel.set()

    def stop(self, reason="人工急停"):
        self.cancel.set()
        self.start_error = reason
        try:
            self.link.emergency()
        finally:
            self.drive.active = self.drive.prepared = None
            self.detail = reason

    def _pulse(self):
        """A lease is renewed only while the drive loop consumes feedback."""
        while not self.halt.wait(0.055):
            try:
                if not self.link.ready:
                    if self.running:
                        self.cancel.set()
                        self.start_error = "串口已断开"
                    continue
                if self.running and not self.cancel.is_set():
                    if self.phase == "比赛中":
                        self.drive.check()
                    else:
                        guard(self.link.fresh())
                active = self.drive.active
                if active and (
                    self.cancel.is_set()
                    or time.monotonic_ns() - max(active[1], self.drive.observed_ns) > 200_000_000
                ):
                    self.stop("轨迹反馈中断")
                    continue
                # Idle pulses update the serial owner but never start a trajectory.
                self.link.send(
                    "TRAJ_CTRL", pack("TRAJ_CTRL", action=2, token=active[0] if active else 1)
                )
            except Exception as exc:
                if self.running and not self.cancel.is_set():
                    try:
                        self.stop(str(exc))
                    except Exception:
                        self.cancel.set()

    def _maintain(self):
        while not self.halt.is_set():
            if not self.owner.locked():
                if self.ready_session != self.link.session:
                    self.drive.transform = None
                    self.compensation.clear()
                for cam in self.cameras.values():
                    try:
                        cam.reconnect()
                    except Exception as exc:
                        cam.error = str(exc)
                if self.link.ready and self.ready_session != self.link.session and self.link.diag:
                    try:
                        self._enter("boot")
                    except Busy:
                        continue
                    try:
                        cfg = Settings(self.paths)
                        sync(self.link, cfg, cancel=self.cancel)
                        self.ready_session = self.link.session
                        self.detail = "连线及限位回读成功"
                    except Exception as exc:
                        self.detail = "连线校验 · " + str(exc)
                    finally:
                        self._leave()
            self.halt.wait(0.8)

    def open(self):
        self.logs.open()
        self.link.open()
        for target in (self._pulse, self._maintain):
            thread = threading.Thread(target=target, daemon=True, name=target.__name__)
            self.workers.append(thread)
            thread.start()

    def close(self):
        if self.owner.locked():
            try:
                self.stop("服务退出")
            except Exception:
                self.cancel.set()
        self.halt.set()
        for worker in self.workers:
            worker.join(1.0)
        self.link.close()
        self.logs.close()
        for camera in self.cameras.values():
            camera.close()
