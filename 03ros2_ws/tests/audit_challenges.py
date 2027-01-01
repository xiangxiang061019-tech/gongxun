"""Counterexamples to verify the admission checks. Only modify in-memory copies of rows."""

from contextlib import closing
from functools import partial
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
import audit_results as audit


def main():
    if not __debug__:
        raise SystemExit("请开启断言")
    audit.audit()
    reference = {s: audit.read(s + "/result.json") for s in audit.STAGES}
    cases = [
        (audit.strip_pair32, "humble/strips.csv", 20, "support", "0.5", "ARM64 窄窗输入与支持数"),
        (audit.strip_pair32, "wrist/strips.csv", 20, "dx", "1.5", "ARM64 窄窗浮点与摘要"),
        (audit.strip32, "wrist/strips.csv", 0, "alignment", "17", "窄窗边界工况"),
        (audit.strip32, "wrist/paired-cost.csv", 0, "v32_ns", "0", "窄窗两版配对"),
        (
            lambda result: audit.scan_floor32(result["motion32"]),
            "motion32/exposure.csv",
            0,
            "v_max_mps",
            "0.29999",
            "扫码记录 v_max_mps",
        ),
        (
            lambda result: audit.scan_floor32(result["motion32"]),
            "motion32/exposure.csv",
            1,
            "x_mm",
            "1411.0",
            "扫码走廊",
        ),
        (audit.restart32, "safety32/shift.csv", 229, "fixed", "0", "定时故障与当前轨迹分组"),
        (audit.restart32, "safety32/boundary.csv", 9, "stopped", "1", "边界保护动作"),
        (audit.restart32, "safety32/boundary.csv", 9, "first_recovery_ms", "100", "边界纯 Z 回撤"),
        (audit.restart32, "safety32/boundary_jaws.csv", 1, "extension_mm", "90.0", "边界闭爪相位"),
        (audit.restart32, "safety32/boundary_bus.csv", 1, "ms", "1", "边界总线顺序"),
        (audit.restart32, "safety32/rest.csv", 1, "last", "6", "撤销反馈稳定区间"),
        (audit.restart32, "safety32/shift.csv", 1, "first_recovery_ms", "139", "撤销后垂直回撤"),
        (audit.restart32, "safety32/shift.csv", 0, "same_window", "3", "同窗实抓次数"),
        (audit.restart32, "safety32/shift_jaws.csv", 2, "x_mm", "2488", "偏置转盘夹点"),
        (audit.restart32, "safety32/shift_jaws.csv", 686, "settled", "1", "分度窗口与夹爪"),
        (audit.controls32, "fly32/exposures.csv", 1, "latch", "0", "两张新曝光锁码"),
        (audit.controls32, "fly32/exposures.csv", 1, "exposure_ns", "100", "飞越帧次序"),
        (
            audit.event_pair32,
            "comparison/v31/matches/gate75/match-40.csv",
            516,
            "phase_s",
            "999",
            "事件模型配对条件",
        ),
        (audit.event_pair32, "matches/gate100/match-89.98.csv", 17, "axes", "0.5", "事件模型均值"),
        (audit.latency, "launch/gate-ack.csv", 500, "post_ack_ns", "0", "相同固件复测"),
        (audit.latency, "launch/launch.csv", 1, "run_id", "1", "发车局号"),
        (audit.latency, "geometry/sdf-timing.csv", 3, "wall_ns", "1000000000", "geometry"),
        (audit.latency, "timing/kernel-timing.csv", 0, "narrow_ns", "1000000000", "timing"),
        (audit.movement, "drive/circuits.csv", 12, "false_stops", "1", "到达和误停"),
        (audit.movement, "drive/circuits.csv", 42, "gap_bound_mm", "-1.00", "净空"),
        (audit.movement, "matches/gate75/match-40.csv", 501, "picks", "111111", "gate75"),
        (audit.movement, "matches/gate100/match-89.98.csv", 0, "elapsed", "181", "gate100"),
        (audit.docking, "comparison/dock/gate100/match-40.csv", 0, "gate", "75", "停靠配对"),
        (audit.inspect_handoff, "commission/handoff.csv", 1, "phase_ms", "100", "收臂交接时序"),
        (audit.visual, "rings/rings.csv", 0, "left_px", "1.5", "full_0"),
        (audit.visual, "arm64/onset_neon.csv", 54, "tick_ms", "-99", "NEON onset"),
        (audit.percent32, "motion32/percent.csv", 3, "join_mps", "0", "速度档双通道"),
        (audit.percent32, "motion32/launch_percent.csv.gz", 9, "gap_mm", "4.99", "各档出库回放"),
        (audit.motion32, "motion32/stop.csv", 0, "outside_zone_mm", "7.99", "默认连续净空"),
        (audit.motion32, "motion32/fly.csv", 23, "min_join_mps", "0", "默认连续净空"),
        (audit.motion32, "motion32/obstacles.csv", 20, "gap_mm", "4.9", "障碍净空"),
        (audit.motion32, "extra32/stress.csv", 5, "min_join_mps", "0", "障碍物连续行驶"),
        (audit.motion32, "budget32/rotations.csv", 0, "count", "5", "载物 R 次数"),
        (audit.visual, "stack_field/field-pixels.csv", 19, "v31", "0" * 64, "同一底盘"),
        (audit.trim32, "safety32/preload.csv", 10, "starts", "1", "预装与实际放行分离"),
        (audit.trim32, "safety32/stop_queue.csv", 3, "writes", "2", "发送锁与撤销"),
        (audit.trim32, "safety32/hover.csv", 0, "commands", "1", "悬停指令"),
        (audit.trim32, "safety32/compensated.csv", 9, "max_travel_x_mm", "5.01", "补偿后运动包络"),
        (audit.controls32, "safety32/tray.csv", 17, "landing", "-1", "托盘先确认后下降"),
        (audit.controls32, "safety32/veto.csv", 0, "fe", "0", "起转撤销"),
        (audit.controls32, "safety32/terminal.csv", 0, "release_ms", "20", "轮速末帧"),
        (audit.controls32, "fly32/flyby.csv", 1, "starts", "1", "扫码刹停"),
        (audit.optical32, "precision32/black_arc.csv", 0, "v32_px", "3", "高光均值"),
        (audit.optical32, "precision32/fusion.csv", 32, "outlier_max_px", "1", "离群误差"),
        (audit.contact_budget32, "chain32/approaches.csv.gz", 12, "grip_ms", "0", "夹放时序"),
        (audit.contact_budget32, "chain32/approaches.csv.gz", 0, "age_ms", "4300", "分度可用窗口"),
        (audit.contact_budget32, "chain32/approaches.csv.gz", 1, "flags", "0", "托盘互锁标志"),
        (
            audit.contact_budget32,
            "chain32/relaxation.csv",
            4,
            "windows_drive24_s",
            "40.0",
            "夹放预算",
        ),
        (audit.chain32, "chain32/matches.csv", 2, "tray_collision", "1", "整局互锁"),
        (audit.chain32, "chain32/matches.csv", 17, "picks", "111111", "实抓顺序"),
        (audit.chain32, "chain32/contacts.csv.gz", 21, "color", "9", "独立夹放次序"),
        (audit.chain32, "chain32/contacts.csv.gz", 116, "x_mm", "500", "独立夹放坐标"),
        (audit.chain32, "chain32/stages.csv.gz", 2, "axes", "999", "八段计时"),
        (audit.contact_budget32, "chain32/phase_budget.csv", 14, "total_s", "86", "停窗预算整局"),
        (
            partial(audit.contact_budget32, folder="default32"),
            "default32/phase_budget.csv",
            2018,
            "raw2_index",
            "80",
            "两轮首窗",
        ),
        (
            partial(audit.chain32, folder="default32"),
            "default32/matches.csv",
            1,
            "z_min",
            "74.99",
            "整局互锁",
        ),
        (audit.world32, "world32/matches.csv", 0, "tray_collision", "1", "视觉整局互锁"),
        (audit.world32, "world32/vision.csv.gz", 5, "prior", "0", "四帧对齐"),
        (audit.world32, "world32/vision.csv.gz", 1, "span_px", "0.8", "四帧对齐"),
        (audit.world32, "world32/vision.csv.gz", 1, "k1_mm", "3.98", "回拍与落点差"),
        (audit.world32, "world32/vision.csv.gz", 0, "k2_mm", "0.12", "禁止把配准残差当偏心"),
        (audit.world32, "world32/stages.csv.gz", 8, "overlap", "1.2", "视觉分段计时"),
        (audit.world32, "world32/contacts.csv.gz", 0, "jaw_y_mm", "1", "独立正运动学"),
        (audit.world32, "world32/contacts.csv.gz", 13, "ring", "9", "实物账本次序"),
        (audit.world32, "world32/contacts.csv.gz", 47, "relative_mm", "0.51", "回抓与二层距离"),
        (audit.camera_pipeline, "pipeline/pipeline.csv", 0, "color", "99", "送帧工况"),
    ]
    real_table = audit.table
    for validator, name, index, column, value, expected in cases:

        def changed(path):
            rows = real_table(path)
            if name == path:
                assert rows[index][column] != value
                rows[index][column] = value
            return rows

        with patch.object(audit, "table", changed):
            try:
                validator(reference)
            except ValueError as error:
                if expected not in str(error):
                    raise
                print("REJECT", name, index, column, str(error))
            else:
                raise AssertionError((name, index, column))
        assert audit.table is real_table
    grid_cases = [
        (0, "seed", "100", "交叉回放漏项"),
        (3, "lag_ms", "31", "交叉回放漏项"),
        (43, "outside_mm", "7.97", "交叉回放安全门槛"),
        (301, "yaw_deg", ".25001", "交叉回放安全门槛"),
        (545, "join_mps", "0.0", "交叉回放安全门槛"),
        (2001, "relaxed", "-1", "交叉回放干预计数"),
    ]
    stream = audit.grid_rows
    for ix, key, value, expected in grid_cases:

        def simulate():
            with closing(stream()) as fp:
                header = "seed index zone mode lag_ms eff_pct drift_mrad_s mount_deg seconds gap_mm outside_mm join_mps cbf relaxed xy_mm yaw_deg".split()
                for j, q in enumerate(fp):
                    if j == ix:
                        assert q[header.index(key)] != value
                        q[header.index(key)] = value
                    yield q

        with patch.object(audit, "grid_rows", simulate):
            try:
                audit.grid32(reference)
            except ValueError as error:
                if expected not in str(error):
                    raise
                print("REJECT grid32", ix, key, str(error))
            else:
                raise AssertionError((ix, key))
    # A complete primary grid cannot excuse a missing side of the
    # launch neighbourhood, or a stale recovered time.
    berth_cases = [
        ("exact_runs", 215),
        ("corrected_s", 35.02),
        ("dense_runs", 31103),
        ("dense_gap_mm", 7.999),
    ]
    for key, value in berth_cases:
        record = audit.read("grid32/result.json")
        assert record["berth"][key] != value
        record["berth"][key] = value
        try:
            audit.grid32(dict(reference, grid32=record))
        except ValueError as error:
            if "启停区两侧绕行与超时复查" not in str(error):
                raise
            print("REJECT berth", key, str(error))
        else:
            raise AssertionError(("berth", key))
    stop_cases = [(0, 3, True), (1, 0, 120000000), (3, 2, 5900), (5, 1, 1178), (6, 3, False)]
    for index, key, value in stop_cases:
        record = audit.read("commission/result.json")
        row = record["table"]["picks"][0]["post_stop"][index]
        assert row[key] != value
        row[key] = value
        try:
            audit.commission_rest32(dict(reference, commission=record))
        except ValueError as error:
            if "试抓短降撤销后双时钟静止复核" not in str(error):
                raise
            print("REJECT commission", index, key, str(error))
        else:
            raise AssertionError((index, key))
    patch_cases = [
        (("patch_motion", "legacy", "frame"), "00" * 28, "旧标定"),
        (("patch_motion", "motion", "handoff", "49"), [1, 1, 1], "动作互锁"),
        (("patch_motion", "button", 2, 2), "PD1_SHORT", "PD1"),
        (("patch_motion", "peer_limits", "cases", 9, 2), 14999, "控制器编码器上限"),
        (("patch_motion", "splits", "confirmed_grips"), 0, "转盘裂块"),
        (("partial_rings", "ambiguous_frames"), 29, "遮挡与锚点"),
        (("partial_rings", "partial_pair", 0, "guide", 0), -54.0, "出界引导"),
        (("patch_io", "mjpeg", "offline", 0), 200, "预览握手"),
        (("patch_io", "frames", "deferred_writer"), False, "唤醒与延迟释放"),
        (("patch_io", "usb", "querycap"), 0, "重枚举"),
        (("patch_services", "health", 4, "accepted"), True, "屏幕及服务"),
        (("patch_services", "upgrade", "early_rollback"), False, "旧服务回滚"),
        (("patch_services", "bridge", "late_callback_safe"), False, "重复发车"),
    ]
    linux = audit.read("humble/patch31_linux.json")
    for path, value, expected in patch_cases:
        payload = audit.read("patch31/result.json")
        row = payload
        for name in path[:-1]:
            row = row[name]
        assert row[path[-1]] != value
        row[path[-1]] = value
        try:
            audit.patch31(payload, linux)
        except ValueError as error:
            if expected not in str(error):
                raise
            print("REJECT", ".".join(map(str, path)), str(error))
        else:
            raise AssertionError(path)
    print(
        "PASS",
        len(cases) + len(grid_cases) + len(patch_cases) + len(berth_cases) + len(stop_cases),
        "semantic challenges",
    )


if __name__ == "__main__":
    main()
