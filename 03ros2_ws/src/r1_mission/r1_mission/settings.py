"""Single writer, per-run snapshots, backward-readable calibration documents."""

from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace as NS

from .workcell_config import (
    ROOT,
    DEFAULTS,
    FACTORY,
    NAMES,
    checked,
    checked_pose,
    merge,
    number,
    read_doc,
    update_file,
)
from .workcell_geometry import work_heights, Z_KEYS
from .camera_ops_extrinsic import active
from .hand_eye import scanned_model


def bounded(value, lo, hi, label):
    n = number(value, label)
    if not lo <= n <= hi:
        raise ValueError(f"{label} 应在 {lo} 至 {hi} 内")
    return n


def boolean(value, label):
    if type(value) is not bool:
        raise ValueError(f"{label} 必须是布尔开关")
    return value


def integer(value, lo, hi, label):
    n = bounded(value, lo, hi, label)
    if not n.is_integer():
        raise ValueError(label + " 应为整数")
    return int(n)


def raw(value):
    return integer(value, 0, 4095, "舵机刻度")


def centi(value):
    return round(100 * number(value, "位置"))


def reachable_top(z_max):
    """Highest integral 0.01 mm floor reachable at 40 mm / 3600 encoder ticks."""
    ticks = centi(z_max) * 3600 // 4000
    return ticks * 4000 // 3600


def limits_from(arm):
    saved = arm.get("arm_limits") or {}
    result = {}
    for i, k in enumerate("zxr"):
        a, b = FACTORY[k]
        row = saved.get(str(i)) or {}
        lo = round(bounded(row.get("min_limit", DEFAULTS[k][0]), a, b, k + " 最小值"), 2)
        hi = round(bounded(row.get("max_limit", DEFAULTS[k][1]), a, b, k + " 最大值"), 2)
        if hi <= lo:
            raise ValueError(k + " 软限位区间无效")
        speed = (400.0, 300.0, 450.0)[i]
        acc = (1500, 800, 1000)[i]
        result[k] = dict(
            min_limit=lo,
            max_limit=hi,
            speed_mm_s=bounded(row.get("speed_mm_s", speed), 1, 3276, k + " 速度"),
            accel_mm_s2=bounded(row.get("accel_mm_s2", acc), 1, 65535, k + " 加速度"),
        )
    # A single persisted cell feeds HOME, rotation, arch gate and readback.
    gate = number((saved.get("2") or {}).get("rotate_min_z_mm", 100.0), "旋转安全高度")
    result["z"]["safe"] = round(checked("z", gate, result), 2)
    if result["z"]["safe"] <= 0.0:
        raise ValueError("旋转安全高度需大于零")
    return result


@dataclass(frozen=True)
class Paths:
    root: Path = ROOT

    @property
    def arm(self):
        return self.root / "r1_ui/arm_calibration.json"

    @property
    def poses(self):
        return self.root / "r1_arm/workcell_poses.json"

    @property
    def race(self):
        return self.root / "r1_mission/race.json"

    @property
    def ops(self):
        return self.root / "r1_mission/ops_calibration.json"

    @property
    def field(self):
        return self.root / "r1_mission/field_layout.json"

    @property
    def station_align_path(self):
        return self.root / "r1_mission/station_align.json"

    @property
    def ring_station_path(self):
        return self.root / "r1_vision/ring_station.json"

    @property
    def optics(self):
        return self.root / "r1_vision/camera_intrinsics.json"

    @property
    def colors(self):
        return self.root / "r1_vision/color_calib.json"


def ops_values(paths, race):
    # Resolve each field independently. Keep race intact for optimistic edits.
    missing = {"mount_deg", "scale_x", "scale_y"}.difference(race)
    legacy = read_doc(paths.ops) if missing else {}
    mount = bounded(
        race.get("mount_deg", legacy.get("ops_mount_yaw_deg", 0.0)), -8, 8, "OPS 安装角"
    )
    pair = legacy.get("ops_scale_xy")
    if pair is None:
        pair = (legacy.get("ops_pos_scale", 1.0),) * 2
    if missing.intersection(("scale_x", "scale_y")) and (
        not isinstance(pair, (list, tuple)) or len(pair) != 2
    ):
        raise ValueError("ops_calibration.json 的 ops_scale_xy 需包含两个倍率，未下发")
    scale = []
    for index, name in enumerate(("scale_x", "scale_y")):
        value = pair[index] if name in missing else race[name]
        scale.append(round(bounded(value, 0.90, 1.10, "OPS 倍率 " + name), 4))
    return mount, tuple(scale)


class Settings:
    def __init__(self, paths=Paths(), *, arm=None, doc=None, race=None):
        self.paths = paths
        self.arm = read_doc(paths.arm) if arm is None else arm
        self.doc = read_doc(paths.poses) if doc is None else doc
        self.race = read_doc(paths.race) if race is None else race
        self.limits = limits_from(self.arm)
        self.r_backlash_deg = round(
            bounded(self.arm.get("r_backlash_deg", 0.0), 0.0, 3.0, "R 回程间隙"), 2
        )
        self.x_backlash_mm = round(
            bounded(self.arm.get("x_backlash_mm", 0.0), 0.0, 3.0, "X 回程间隙"), 2
        )
        self.unidirectional_approach = boolean(
            self.arm.get("unidirectional_approach", False), "单向趋近"
        )
        self.flyby_qr = boolean(self.race.get("flyby_qr", True), "飞越扫码")
        qr_override = str(self.race.get("qr_override") or "").strip()
        if qr_override:
            from r1_vision.qr import valid as valid_qr

            if not valid_qr(qr_override):
                raise ValueError(f"临时自动任务码格式无效: {qr_override!r}")
        self.qr_override = qr_override
        self.problems = {}
        try:
            self.work_z, self.transfer_z = work_heights(self.doc, self.limits)
        except (ValueError, TypeError) as exc:
            self.work_z, self.transfer_z = {}, self.limits["z"]["safe"]
            self.problems["work_z"] = str(exc)
        self.z_max = self.limits["z"]["max_limit"]
        self.x_max = self.limits["x"]["max_limit"]
        self.r_safe_z = self.limits["z"]["safe"]
        self.mount, self.scale = ops_values(paths, self.race)
        self.servo = self.arm.get("gripper") or {}
        self.grip_speed = integer(self.servo.get("speed", 400), 1, 4095, "夹爪速度")
        self.tray = self.doc.get("tray_turntable") or {}
        self.tray_slot = integer(self.tray.get("selected_slot", 0), 0, 2, "托盘槽位")
        self.tray_speed = integer(self.tray.get("speed", 1500), 1, 4095, "托盘速度")
        self.trims = self.doc.get("turntable_trim") or {}
        self.ring_trim = self.doc.get("ring_trim") or {}
        self.assist_margin_mm = bounded(self.doc.get("assist_margin_mm", 2.0), 0, 15, "直放余量")
        for key in ("hand_eye", "hand_eye_scan", "hand_eye_reference", "camera_ops_extrinsic"):
            setattr(self, key, self.doc.get(key))
        for key in NAMES:
            value = self.doc.get(key)
            try:
                setattr(self, key, NS(**checked_pose(key, value, self.limits)) if value else None)
            except (ValueError, TypeError) as exc:
                self.problems[key] = str(exc)
                setattr(self, key, None)
        self.ops_flags = self.race.get("ops_flags", {})
        self.pose_ready = all(getattr(self, k) is not None for k in NAMES)

    def grip(self):
        a, b, c = (raw(self.servo.get(k + "_raw")) for k in ("closed", "center", "open"))
        if abs(c - a) < 16 or not min(a, c) < b < max(a, c):
            raise ValueError("请按全闭、中位、全开标定夹爪")
        return a, b, c

    def slot(self, index):
        i = integer(index, 0, 2, "槽位")
        if not (int(self.tray.get("captured_mask", 0)) & (1 << i)):
            raise ValueError(f"请标定托盘槽位 {i + 1}")
        return raw(self.tray["slot_positions"][str(i)])

    def tray_pose(self):
        item = self.tray.get("load_pose") or {}
        if not item.get("saved") or Z_KEYS[3] not in self.work_z:
            raise ValueError("请示教托盘装卸位和工作高度")
        return dict(
            x=checked("x", item["x"], self.limits),
            r=checked("r", item["r"], self.limits),
            z=self.work_z[Z_KEYS[3]],
        )

    def calibration_problems(self):
        # Check the live documents. Online colour calibration can replace them.
        issues = dict(self.problems)
        if self.paths.colors.exists():
            try:
                samples = (read_doc(self.paths.colors).get("lab") or {}).get("samples_bgr")
                if not isinstance(samples, dict) or not any(
                    isinstance(samples.get(str(i)), list) and len(samples[str(i)]) >= 3
                    for i in range(1, 7)
                ):
                    issues["color"] = (
                        "color_calib.json 缺少有效的 lab.samples_bgr，请在颜色标定中重新采样并保存"
                    )
            except (OSError, ValueError, AttributeError, TypeError):
                issues["color"] = "color_calib.json 无法读取，请检查格式并重新标定颜色"
        ext = self.camera_ops_extrinsic
        if isinstance(ext, dict) and ext.get("optics"):
            from r1_vision.optics_undistort import current

            try:
                lens = current((1920, 1080), self.paths.optics)
                if not lens.enabled or lens.document() != ext["optics"]:
                    issues["optics"] = (
                        "camera_intrinsics.json 与三环外参绑定的内参不一致，"
                        "请核对内参并重新标定外参和手眼"
                    )
            except (OSError, TypeError, ValueError, KeyError, AttributeError):
                issues["optics"] = "camera_intrinsics.json 内参无效，请重新标定相机"
        return issues

    def complete(self, *, lens=None):
        issues = self.calibration_problems()
        if issues:
            raise ValueError(" · ".join(issues.values()))
        top = reachable_top(self.z_max)
        if centi(self.transfer_z) > top:
            raise ValueError("Z 上限内没有可到达的拱门编码器位置，请核对工作 Z 与旋转高度")
        if not self.pose_ready or len(self.work_z) != 4:
            raise ValueError("需示教行车、扫码、转盘、三环姿态及四个工作 Z")
        if self.travel.x > 5.0 or self.travel.z < self.r_safe_z:
            raise ValueError("行车姿态 X 超过 5 mm 或 Z 未达到旋转门槛")
        self.grip()
        self.tray_pose()
        slots = [self.slot(i) for i in range(3)]
        if len(set(slots)) != 3:
            raise ValueError("托盘三点不能重复")
        if centi(self.work_z[Z_KEYS[0]]) + 1800 > top:
            raise ValueError("转盘 Z 上方没有 18 mm 悬停行程")
        ext = active(self)
        model = scanned_model(self)
        if not ext.optics or model.optics != ext.optics or not ext.pose_6d:
            raise ValueError("相机内参、外参与手眼未绑定")
        if lens is not None and (not lens.enabled or lens.document() != model.optics):
            raise ValueError("当前光学标定已变化，请重新测量外参和手眼")
        h = self.work_z[Z_KEYS[2]] - self.work_z[Z_KEYS[1]]
        bounded(self.hand_eye_scan.get("h_eff_mm"), 1.0, min(h, 120.0), "特征高度")
        on_x = self.hand_eye_scan.get("cam_on_x")
        if (
            type(on_x) != bool
            or (on_x and not self.hand_eye_scan.get("x_shift_dir"))
            or not (self.hand_eye_scan.get("measured") or {}).get("PX")
        ):
            raise ValueError("请完成 PX 随动标定")
        if self.turntable_view.z < self.r_safe_z:
            raise ValueError("转盘观测位过低")
        from .polar_pick import camera_pose

        camera_pose(self, vars(self.turntable_view))
        return True

    def display(self):
        return dict(
            limits=self.limits,
            r_backlash_deg=self.r_backlash_deg,
            x_backlash_mm=self.x_backlash_mm,
            unidirectional_approach=self.unidirectional_approach,
            flyby_qr=self.flyby_qr,
            qr_override=self.qr_override,
            work_z=self.work_z,
            gripper=self.servo,
            tray=self.tray,
            problems=self.calibration_problems(),
            grip_speed=self.grip_speed,
            tray_slot=self.tray_slot,
            tray_speed=self.tray_speed,
            views={k: vars(getattr(self, k)) for k in NAMES if getattr(self, k)},
            scale_x=self.scale[0],
            scale_y=self.scale[1],
            mount_deg=self.mount,
            ring_trim=self.ring_trim,
            turntable_trim=self.trims,
            hand_eye=bool(self.hand_eye),
            scan=bool(self.hand_eye_scan),
            extrinsic=bool(self.camera_ops_extrinsic),
            table=self.doc.get("turntable_calibration", {}),
            assist_margin_mm=self.assist_margin_mm,
        )

    def edit(self, *, arm=None, doc=None, race=None):
        patches = [(k, p) for k, p in (("arm", arm), ("doc", doc), ("race", race)) if p is not None]
        if len(patches) != 1:
            raise ValueError("每次仅更新一份标定文件")
        key, patch = patches[0]
        values = {k: getattr(self, k) for k in ("arm", "doc", "race")}
        path = self.paths.poses if key == "doc" else getattr(self.paths, key)
        original = values[key]
        # A calibration is one observation. Never merge in stale subfields.
        replace_keys = (
            {
                "hand_eye",
                "hand_eye_scan",
                "hand_eye_reference",
                "camera_ops_extrinsic",
                "turntable_calibration",
            }
            & set(patch)
            if key == "doc"
            else set()
        )
        values[key] = merge({k: v for k, v in original.items() if k not in replace_keys}, patch)
        updated = Settings(self.paths, **values)
        for name, message in updated.problems.items():
            if (
                name not in self.problems
                or name in patch
                or (name == "work_z" and set(Z_KEYS) & set(patch))
            ):
                raise ValueError(message)
        update_file(path, patch, expected=original, replace_keys=replace_keys)
        return updated
