#!/usr/bin/env python3
"""Offline RK3588-V3 release qualification. No robot, ROS daemon or service access."""

from __future__ import annotations
import argparse
import hashlib
import importlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import time
import traceback

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "03ros2_ws/src"
TEST = ROOT / "tests"
STAGES = (
    "structure",
    "protocol",
    "launch",
    "entry",
    "camera",
    "vision",
    "commission",
    "display",
    "web",
    "geometry",
    "drive",
    "matches",
    "rings",
    "stack",
    "stack_field",
    "timing",
    "onset",
    "shutter",
    "arm64",
    "patch31",
    "patch322",
    "table32",
    "precision32",
    "bench32",
    "recorder32",
    "motion32",
    "extra32",
    "fly32",
    "safety32",
    "budget32",
    "chain32",
    "default32",
    "world32",
    "grid32",
)


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, help="本次结果新目录，不得位于发布树内")
    p.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    p.add_argument(
        "--peers",
        nargs=2,
        metavar=("01OPS-V3.1", "F429-V6.2.2"),
        type=Path,
        help="可填两个原版 ZIP 或两个解压后的同名目录",
    )
    p.add_argument(
        "--only",
        nargs="+",
        choices=(*STAGES, "humble"),
        help="只复测指定项。已构建的 Linux 额外执行 humble",
    )
    p.add_argument("--strict", action="store_true", help="任一硬指标未达到时返回 2")
    p.add_argument(
        "--arm64",
        choices=("auto", "emulate", "native"),
        default="auto",
        help="auto 在 Linux ARM64 真机用本机指令，其他主机用 AArch64 ELF 仿真",
    )
    p.add_argument("--cross-cc", help="Zig 0.13 或 aarch64-linux-gnu-gcc 路径")
    p.add_argument("--turbojpeg", type=Path, help="本机 TurboJPEG 库，用于按生产解码方式回放 MJPEG")
    p.add_argument(
        "--jpeg-sdk",
        type=Path,
        help="可选的离线测试 libjpeg-turbo SDK，含 include/jpeglib.h 和 lib/libjpeg.a",
    )
    a = p.parse_args()
    if a.jpeg_sdk:
        os.environ["R1_TEST_JPEG_SDK"] = str(a.jpeg_sdk.resolve(strict=True))
    if a.turbojpeg:
        a.turbojpeg = a.turbojpeg.resolve(strict=True)
        os.environ["R1_TEST_TURBOJPEG"] = str(a.turbojpeg)
    if not __debug__ or os.getenv("PYTHONOPTIMIZE"):
        p.error("测试依赖断言，请禁用 -O 和 PYTHONOPTIMIZE")
    if not 1 <= a.workers <= 32:
        p.error("workers 必须为 1 至 32")
    if a.output is None:
        a.output = Path(tempfile.mkdtemp(prefix="rk-v3-"))
    a.output = a.output.resolve()
    if a.output == ROOT or ROOT in a.output.parents:
        p.error("请使用发布目录外的独立输出目录")
    a.output.mkdir(exist_ok=True, parents=True)
    if any(a.output.iterdir()):
        p.error("为保留原始证据，请使用新的输出目录")
    if a.peers:
        a.peers = [q.resolve() for q in a.peers]
    return a


def paths(folder):
    os.environ["R1_CONFIG_HOME"] = str(folder / "isolated")
    os.environ["R1_RUNTIME_DIR"] = str(folder / "run")
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    os.environ["PYTHONUTF8"] = "1"
    for key in (
        "OPENBLAS_NUM_THREADS",
        "OMP_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
    ):
        os.environ[key] = "1"
    sys.dont_write_bytecode = True
    sys.path[:0] = list(
        map(
            str,
            [
                ROOT / "deploy",
                TEST,
                *[SRC / n for n in ("r1_base", "r1_vision", "r1_mission", "r1_ui")],
                ROOT,
            ],
        )
    )
    import cv2

    cv2.setNumThreads(1)


def jsonable(obj):
    if isinstance(obj, Path):
        return obj.name
    if hasattr(obj, "tolist"):
        return obj.tolist()
    raise TypeError(type(obj))


def write(path, data):
    # Save success and failure records incrementally, even for long replays.
    packet = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False, default=jsonable)
    path.write_text(packet + "\n", "utf8", newline="\n")


def versions():
    import cv2
    import numpy

    out = dict(
        platform=platform.system(),
        host=platform.machine(),
        python=platform.python_version(),
        cv2=cv2.__version__,
        numpy=numpy.__version__,
    )
    for name in (
        "zxing-cpp",
        "qrcode",
        "pillow",
        "pyserial",
        "setuptools",
        "unicorn",
        "capstone",
        "pyelftools",
        "ziglang",
    ):
        try:
            out[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            pass
    return out


def source_hash():
    h = hashlib.sha256()
    for p in sorted(SRC.rglob("*"), key=lambda p: p.relative_to(SRC).as_posix()):
        if p.is_file() and not any(v == "__pycache__" or v.endswith(".egg-info") for v in p.parts):
            h.update(p.relative_to(SRC).as_posix().encode("utf8") + b"\0")
            h.update(hashlib.sha256(p.read_bytes()).digest())
    return h.hexdigest()


def harness_hash():
    """Bind the compiled fixture, test drivers and gate logic to the report."""
    h = hashlib.sha256()
    for base in (ROOT / "deploy", TEST):
        for p in sorted(base.rglob("*"), key=lambda p: p.relative_to(ROOT).as_posix()):
            if p.is_file() and not any(
                v == "__pycache__" or v.endswith(".egg-info") for v in p.parts
            ):
                h.update(p.relative_to(ROOT).as_posix().encode("utf-8") + b"\0")
                h.update(hashlib.sha256(p.read_bytes()).digest())
    return h.hexdigest()


def matches(folder, launch):
    from match_replay import run

    result = {}
    # Re-run the event clock, including 50 Hz quantization. Subtracting the
    # launch difference from a previous finish time misses disk-phase changes.
    full = launch["launch"]["max"] * 0.001 if launch else 0.109
    quick = launch["patched"]["max"] * 0.001 if launch else 0.109
    for name, gate, matrix, delay in (
        ("gate75", 75.0, True, full),
        ("ring_orders", 75.0, False, full),
        ("gate85", 85.0, True, full),
        ("gate100", 100.0, True, full),
        ("patched75", 75.0, True, quick),
        ("patched85", 85.0, True, quick),
        ("patched100", 100.0, True, quick),
    ):
        where = folder / name
        where.mkdir()
        rows = run(where, phase_matrix=matrix, gate=gate, launch=delay)
        assert all(x["n"] == x["strict"] == 1296 for x in rows.values())
        print(name, [(k, round(v["median"], 4), v["peak"]) for k, v in rows.items()], flush=True)
        result[name] = rows
    return result


def same_events(first, second):
    import csv

    with first.open(encoding="utf8") as f, second.open(encoding="utf8") as g:
        left, right = list(csv.reader(f)), list(csv.reader(g))
    assert len(left) == len(right) == 3601
    drift = sum(a[:6] + a[8:] != b[:6] + b[8:] for a, b in zip(left, right))
    return dict(comparisons=len(left) - 1, changed_decision_or_time=drift)


def arm_replay(folder, work, args, completed):
    import onset_replay

    native = platform.system() == "Linux" and platform.machine().lower() in ("aarch64", "arm64")
    if args.arm64 == "native" and not native:
        raise RuntimeError("native 需要 Linux ARM64")
    use_cpu = native and args.arm64 != "emulate"
    emu = None
    if use_cpu:
        result = {"machine": "Linux ARM64 native"}
    else:
        import neon_checks

        emu = neon_checks.build(work / "cross", args.cross_cc)
        result = neon_checks.verify(emu)
    for key in ("onset", "shutter"):
        if not use_cpu or key not in completed:
            result[key] = onset_replay.run(folder, args.workers, finite=key == "shutter", neon=emu)
        else:
            result[key] = completed[key].copy()
            result[key]["reuse"] = key
        case = result[key]
        assert case["passing"] == 2400 and case["false_stops"] == 0
        if not use_cpu and key in completed:
            case["agreement"] = same_events(
                folder.parent / key / completed[key]["csv"], folder / case["csv"]
            )
            assert case["agreement"]["changed_decision_or_time"] == 0, case["agreement"]
    return result


def evaluate(completed):
    gates = {}

    def gate(label, ok, value):
        gates[label] = dict(ok=bool(ok), observed=value)

    if "patch322" in completed:
        result = completed["patch322"]
        gate("v322_six_cases", set(result) == {
            "low_z", "tray", "limits", "repeated_arrival", "clamped_qr", "exposure"
        }, sorted(result))
    if "launch" in completed:
        data = completed["launch"]
        for name in ("zero", "launch", "patched"):
            gate(name + "_under_120ms", data[name]["max"] < 120.0, data[name])
        for name, records in data["lost_gate_ack"].items():
            gate(name + "_gate_ack_loss_under_120ms", records["max"] < 120.0, records)
    if "drive" in completed:
        data = completed["drive"]
        gate(
            "drive_5x864",
            len(data) == 5
            and all(
                x["arrivals"] == 6912 and x["collisions"] == x["false_stops"] == 0
                for x in data.values()
            ),
            {k: v["min_gap_bound_mm"] for k, v in data.items()},
        )
    if "matches" in completed:
        for scenario, totals in completed["matches"].items():
            for height, row in totals.items():
                gate(
                    scenario + "_" + height + "mm",
                    row["median"] <= 145.0 and row["peak"] <= 168.0,
                    [row["median"], row["peak"]],
                )
    if "geometry" in completed:
        t = completed["geometry"]["sdf"]["max_ms"]
        gate("host_field_below_100us", t < 0.1, t)
    if "timing" in completed:
        t = completed["timing"]["narrow_ms"]["max"]
        gate("host_narrow_below_150us", t < 0.15, t)
    for key in ("stack", "stack_field"):
        if key in completed:
            row = completed[key]["abs"]
            gate(key + "_p99_and_max", row["p99"] <= 1.5 and row["maximum"] <= 1.95, row)
    if "rings" in completed:
        p = max(
            v for r in completed["rings"].values() for k, v in r.items() if k.endswith("p99_px")
        )
        gate("rings_below_0015px", p <= 0.015, p)
    if "humble" in completed:
        gtk = completed["humble"]["gtk"]
        gate(
            "installed_gtk_xvfb",
            gtk["model_mm"] >= 12 and gtk["sampled_ms"] < 100.0,
            [gtk["model_mm"], gtk["sampled_ms"]],
        )
    if "display" in completed:
        row = completed["display"]
        gate(
            "nominal_height_and_buffer",
            row["nominal_mm"] >= 12 and row["confirmed_to_buffer_max_ms"] < 100,
            [row["nominal_mm"], row["confirmed_to_buffer_max_ms"]],
        )
    for key in ("onset", "shutter"):
        if key in completed:
            row = completed[key]
            gate(
                key + "_model_22ms",
                row["maximum"] <= 22 and row["false_stops"] == 0,
                row["maximum"],
            )
            # Substitute the observed host decode and veto times for the
            # assumed delivery/check intervals. This still excludes USB and scheduling.
            if "wall" in row:
                wall = row["wall"]
                gate(
                    key + "_host_projection_22ms",
                    wall["misses"] == 0,
                    wall["model_plus_cpu_ms"]["max"],
                )
        if "arm64" in completed:
            row = completed["arm64"][key]
            gate(
                key + "_arm64_model_22ms",
                row["maximum"] <= 22 and row["false_stops"] == 0,
                row["maximum"],
            )
    # Keep the V3.1 gates intact. The closed-loop time targets have their
    # own names and must be computed from the live dual-controller replay.
    if "protocol" in completed:
        row = completed["protocol"]
        locked = {
            "protocol_v2.json": "eafcd616627fd9fd1ec8ece769cba4d940cde896be37ac9d3682c0a6fccebc59",
            "r1_proto_v2.json": "aa825d0c13e74580a119fbe8eeb7b59396fb9b500dcaa8cf6ae2786788b09eb8",
        }
        gate(
            "v32_peer_bytes",
            row["documents"] == locked and row["peer_sources"] == 92,
            row["documents"],
        )
    if "motion32" in completed:
        data = completed["motion32"]
        for name, row in data["benchmark"].items():
            gate(
                "v32_drive_" + name + "_27_5s",
                row["peak_s"] <= 27.5,
                [row["median_s"], row["peak_s"]],
            )
            gate(
                "v32_clearance_" + name,
                row["cases"] == 216
                and row["collisions"] == row["stops_in_rough"] == row["cbf_ticks"] == 0
                and row["min_gap_mm"] >= 5.0 - 1.0e-8
                and row["min_outside_mm"] >= 8.0,
                [row["min_gap_mm"], row["min_outside_mm"], row["cbf_ticks"]],
            )
        percent = data["percent"]
        gate(
            "v32_speed_scale_grid",
            percent["cases"] == 408
            and percent["launches"] == 44064
            and percent["gain_s"] > 0
            and percent["seam_error"] < 1.0e-8
            and percent["cbf"] == percent["launch_cbf"] == percent["launch_relaxed"] == 0
            and min(percent["gap_mm"], percent["launch_gap_mm"]) >= 5.0 - 1.0e-8
            and min(percent["outside_mm"], percent["launch_outside_mm"]) >= 8.0,
            [percent["cases"], percent["launches"], percent["cbf"], percent["launch_cbf"]],
        )
        row = data["layouts"]
        gate(
            "v32_obstacles",
            row["first_set"] >= 50
            and row["feasible"] + len(row["blocked"]) == row["requested"]
            and row["collisions"] == row["stops_in_rough"] == 0
            and row["min_gap_mm"] >= 5.0 - 1.0e-8
            and row["outside_zone_mm"] >= 8.0
            and row["plan_all_max_ms"] < 200.0,
            row["plan_all_max_ms"],
        )
        t = max([b["both_ms"] for b in data["benchmark"].values()] + [row["plan_all_max_ms"]])
        gate("v32_preview_150ms", t < 150.0, t)
    if "extra32" in completed:
        row = completed["extra32"]
        gate("v32_extended_200ms", row["preview_all_max_ms"] < 200.0, row["preview_all_max_ms"])
        gate("v32_extended_150ms", row["preview_all_max_ms"] < 150.0, row["preview_all_max_ms"])
        gate(
            "v32_extended_clearance",
            row["collisions"] == row["stops_in_rough"] == 0
            and row["min_gap_mm"] >= 5.0 - 1.0e-8
            and row["outside_zone_mm"] >= 8.0
            and row["layouts"] == row["feasible"] + len(row["independent_blocked"]),
            [row["feasible"], row["layouts"], row["min_gap_mm"], row["outside_zone_mm"]],
        )
    if "grid32" in completed:
        row = completed["grid32"]
        check = row["regression"]
        gate(
            "v32_obstacle_speed_regression",
            check["pairs"] == 29
            and check["layouts"] == 19
            and check["conditions"] == 216
            and check["full_routes"] == 216 * (29 + check["fly"])
            and check["failures"] == check["collisions"] == 0
            and check["min_gap_mm"] >= 5.0 - 1.0e-8
            and check["outside_mm"] >= 8.0
            and check["min_join_mps"] > 0.01
            and check["peak_xy_mm"] <= 3.0
            and check["peak_yaw_deg"] <= 0.25,
            [check["full_routes"], check["outside_mm"], check["peak_xy_mm"], check["peak_yaw_deg"]],
        )
        door = row["aisle"]
        gate(
            "v32_aisle_sweep",
            door["variants"] == 714
            and door["layout_zones"] == 1428
            and door["original_layout_routes"] == 51 * 216 * 2
            and door["edge_routes"] == 80 * 216 * 2
            and door["full_routes"] == 51 * 216 * 2 + 1427 * 5 * 8 * 2 + 79 * 2 * (216 - 8)
            and door["failures"] == door["collisions"] == 0
            and door["previous_rough_mm"] < 0
            and door["corrected_rough_mm"] >= door["outside_mm"] >= 8.0
            and door["min_gap_mm"] >= 5.0 - 1.0e-8
            and door["min_join_mps"] > 0.01
            and door["peak_xy_mm"] <= 3.0
            and door["peak_yaw_deg"] <= 0.25,
            [
                door["full_routes"],
                door["outside_mm"],
                door["corrected_rough_mm"],
                door["peak_yaw_deg"],
            ],
        )
        mouth = row["berth"]
        gate(
            "v32_launch_sweep",
            mouth["layouts"] == 1728
            and mouth["rate_pairs"] == 1728 * 3
            and mouth["exact_runs"] == 3 * 216
            and mouth["exit"]["previous_below_or_equal"] == 36
            and mouth["exit"]["first_legs"] == 51 * 216
            and mouth["exit"]["minimum_mps"] > 0.010
            and mouth["dense_runs"] == 48 * 3 * 216
            and mouth["dense_gap_mm"] >= 8.0
            and mouth["full_routes"] == 3 * (49 * 216 + 1679 * 8) + mouth["fly_runs"]
            and mouth["failures"] == mouth["collisions"] == 0
            and mouth["previous_plan_s"] > 70.0
            and 0 < mouth["corrected_s"] < 18.0
            and mouth["outside_mm"] >= 8.0
            and mouth["min_gap_mm"] >= 5.0 - 1.0e-8
            and mouth["min_join_mps"] > 0.01
            and mouth["peak_xy_mm"] <= 3.0
            and mouth["peak_yaw_deg"] <= 0.25,
            [
                mouth["full_routes"],
                mouth["outside_mm"],
                mouth["corrected_s"],
                mouth["peak_yaw_deg"],
            ],
        )
        gate(
            "v32_full_obstacle_grid",
            row["failures"] == row["collisions"] == 0
            and row["stop"] == 897
            and row["conditions"] == 216
            and row["full_routes"] == 216 * (row["stop"] + row["fly"])
            and row["min_gap_mm"] >= 5.0 - 1.0e-8
            and row["outside_mm"] >= 8.0
            and row["peak_yaw_deg"] <= 0.25
            and row["peak_xy_mm"] <= 3.0,
            [row["full_routes"], row["outside_mm"], row["peak_xy_mm"], row["peak_yaw_deg"]],
        )
    for name, prefix in (("chain32", "v32_match_"), ("default32", "v32_default_match_")):
        if name not in completed:
            continue
        row = completed[name]
        t = row["timing"]["elapsed"]
        gate(prefix + "median_112s", t["median"] <= 112.0, t["median"])
        gate(
            prefix + "peak_132s",
            t["max"] <= 132.0 and row["margin_s"] >= 48.0,
            [t["max"], row["margin_s"]],
        )
        gate(
            prefix + "order",
            row["strict_order"] == row["total"] == 1296
            and row["contacts"] == 62208
            and row["landings"] == 31104,
            row["strict_order"],
        )
        gate(
            prefix + "safety",
            row["tray_collision"] == row["collisions"] == 0
            and row["max_x_mm"] <= 5.0
            and row["min_z_mm"] >= row["reference"]["gate"]
            and row["min_gap_mm"] >= 5.0 - 1.0e-8
            and row["outside_mm"] >= 8.0
            and row["max_release_mps"] < 0.001
            and row["max_release_rads"] < 0.005,
            [row["tray_collision"], row["collisions"], row["max_x_mm"], row["min_z_mm"]],
        )
    if "world32" in completed:
        row = completed["world32"]
        t = row["times"]["total_s"]
        gate("v32_world_median_112s", t["median"] <= 112.0, t["median"])
        gate(
            "v32_world_peak_132s",
            t["max"] <= 132.0 and row["margin_s"] >= 48.0,
            [t["max"], row["margin_s"]],
        )
        gate(
            "v32_world_control",
            row["total"] == row["strict_order"] == 1296
            and row["contacts"] == 62208
            and row["collisions"] == row["tray_collision"] == 0
            and row["landings"] == 31104
            and row["min_gap_mm"] >= 5.0 - 1.0e-8
            and row["outside_mm"] >= 8.0
            and row["min_z_mm"] >= row["gate"]
            and row["max_x_mm"] <= 5.0
            and row["peak_raw_x_mm"] <= 77.4,
            [row["contacts"], row["min_gap_mm"], row["outside_mm"], row["peak_raw_x_mm"]],
        )
        e = row["error_on_worst_item"]
        gate(
            "v32_world_fixed_images",
            row["frames"] >= 31104
            and row["fixes"] == 7776
            and row["corrections"] == 5184
            and max(e["abs_mm"]["max"], e["stack_mm"]["max"]) < 1.95,
            [
                row["frames"],
                row["fixes"],
                row["corrections"],
                e["abs_mm"]["max"],
                e["stack_mm"]["max"],
            ],
        )
    if "fly32" in completed:
        row = completed["fly32"]
        gate(
            "v32_fly_and_recovery",
            row["cases"] == 40
            and row["early"] == 20
            and row["recovered"] == 18
            and row["opaque"] == 2
            and row["adjusted"] >= 2
            and row["stale_decode_rejected"],
            [row["early"], row["recovered"], row["opaque"], row["adjusted"]],
        )
        custom = row["obstacles"]
        gate(
            "v32_obstacle_rescan",
            custom["layouts"] == 1140
            and custom["blocked"] == 3
            and custom["fly"] + custom["stop_only"] == 1137
            and custom["late"] == 3 * custom["fly"] > 0
            and custom["delayed"] == custom["fly"]
            and custom["adjusted"] > 0
            and custom["min_gap_mm"] >= 5.0 - 1.0e-8
            and custom["outside_mm"] >= 8.0
            and custom["max_raw_mm"] < 4.0,
            [custom["fly"], custom["late"], custom["adjusted"], custom["outside_mm"]],
        )
    if "safety32" in completed:
        row = completed["safety32"]
        edges = row["envelope"]
        retry = row["restart"]
        gate(
            "v32_indexed_stop_recovery",
            retry["feedback"] == 19
            and retry["attempted"] == 230
            and retry["confirmed"] == 684
            and retry["ordinary"] == 216
            and retry["latched"] == 3
            and retry["recovered"] > 0
            and retry["earliest_ms"] >= 220
            and retry["same_6400"] == 11
            and retry["error_mm"] < 1.0,
            retry,
        )
        gate(
            "v32_staged_release",
            row["preload"] == dict(cases=28, starts=2, aborts=26, unauthorized_starts=0)
            and row["tx_gate"] == dict(cases=8, pending=0, after_stop=0),
            [row["preload"], row["tx_gate"]],
        )
        gate(
            "v32_hover_position",
            row["hover"]["cases"] == 44 and row["hover"]["denied"] == 12,
            row["hover"],
        )
        gate(
            "v32_compensated_transfer",
            row["compensated"]["contacts"] == 576
            and row["compensated"]["positive_steps"] == 72
            and row["compensated"]["max_travel_x_mm"] <= 5.0,
            row["compensated"],
        )
        gate(
            "v32_terminal_wheels",
            row["terminal"]["cases"] == 4 and row["terminal"]["earliest_ms"] >= 300,
            row["terminal"],
        )
        gate(
            "v32_tray_interlock",
            row["tray"]["cases"] == 2520
            and row["tray"]["invalid_descents"] == 0
            and row["veto"]["vertical_recovery"] == 10
            and row["veto"]["latched"] == 2,
            row["tray"],
        )
        gate(
            "v32_envelope_interlock",
            edges["unauthorized_starts"] == 0 and edges["before"] == edges["aborts"] == 12,
            edges,
        )
    if "precision32" in completed:
        row = completed["precision32"]
        x = row["fusion"]
        gate(
            "v32_fusion_015px",
            x["trials"] >= 1024
            and x["injected_px"] == 3
            and x["worst_px"] < 0.15
            and x["gain"] >= 2.0,
            x,
        )
        x = row["glare"]
        gate(
            "v32_glare",
            x["after_px"]["mean"] < x["before_px"]["mean"]
            and x["after_px"]["p95"] < x["before_px"]["p95"],
            x,
        )
    if "bench32" in completed:
        row = completed["bench32"]
        x = row["backlash"]
        gate(
            "v32_backlash",
            x["config"]["diag_bytes"] == 68
            and x["config"]["rollback_verified"]
            and x["r_backlash_cdeg"] == 23
            and x["x_backlash_cmm"] == 40
            and len(row["releases"]) == 3
            and all(r["after_mm"] < r["before_mm"] for r in row["releases"]),
            x["config"],
        )
    if "recorder32" in completed:
        row = completed["recorder32"]
        gate(
            "v32_recorder",
            row["retained"] == 30
            and row["stages"] == 8
            and row["api"]
            and not row["queue_blocked"]
            and row["jpeg_bytes"] > 0,
            row["retained"],
        )
    return gates


def main():
    args = arguments()
    dest = args.output
    steps = [n for n in STAGES if not args.only or n in args.only]
    if (args.only and "humble" in args.only) or (
        not args.only
        and sys.platform.startswith("linux")
        and (ROOT / "03ros2_ws/install/local_setup.bash").is_file()
    ):
        steps.append("humble")
    print("Results", dest, flush=True)
    work = Path(tempfile.mkdtemp(prefix="rk-v3-work-"))
    paths(work)
    from native import compile_to

    results = {}
    failed = {}
    summary = dict(
        environment=versions(),
        source_sha256=source_hash(),
        harness_sha256=harness_hash(),
        planned=steps,
        passed=[],
        failures=failed,
        wall_seconds={},
        hardware=False,
        model="offline only; match, launch and onset deadlines use modeled clocks. GUI, kernel and stage costs use wall time.",
    )
    libs = set()
    for n in steps:
        if n == "humble":
            continue
        if n != "structure":
            libs.add("field")
        if n not in ("structure", "geometry", "drive", "motion32", "extra32", "budget32", "grid32"):
            libs.add("vision")
        if n in ("patch322", "fly32", "safety32", "chain32", "default32", "world32"):
            libs.add("chain")
        if n in ("protocol", "launch", "entry", "commission", "patch31", "bench32", "world32"):
            libs.update(("serial", "gate"))
        if n in (
            "protocol",
            "launch",
            "entry",
            "commission",
            "patch31",
            "patch322",
            "bench32",
            "table32",
            "world32",
            "motion32",
            "extra32",
            "grid32",
            "safety32",
            "budget32",
            "geometry",
            "drive",
            "matches",
            "stack_field",
            "arm64",
            "timing",
            "onset",
            "shutter",
        ):
            libs.add("rig")
    start = time.monotonic()
    if libs:
        compile_to(work / "lib", libs)

    def stage(name, folder):
        def call(module, *a, **kw):
            return importlib.import_module(module).run(*a, **kw)

        if name == "humble":
            subprocess.run(
                ["/usr/bin/bash", str(ROOT / "deploy/humble.bash"), str(folder)], check=True
            )
            return {
                name: json.loads((folder / (name + ".json")).read_bytes())
                for name in (
                    "gtk",
                    "camera",
                    "rollback",
                    "native",
                    "vision",
                    "entry",
                    "patch31_linux",
                )
            }
        if name == "structure":
            return call("deployment_checks", work / "deploy")
        if name == "protocol":
            return call("protocol_checks", args.peers)
        if name == "default32":
            return call("chain32", folder, workers=args.workers, production_dock=True)
        if name in ("chain32", "grid32", "world32", "fly32"):
            return call(name, folder, workers=args.workers)
        if name == "matches":
            return matches(folder, results.get("launch"))
        if name == "drive":
            return call("drive_replay", folder, workers=args.workers)
        if name == "camera":
            return call("camera_checks")
        if name == "stack":
            return importlib.import_module("stack_replay").qualify(folder)
        if name == "timing":
            return importlib.import_module("onset_replay").benchmark(folder)
        if name in ("onset", "shutter"):
            value = call("onset_replay", folder, args.workers, finite=name == "shutter")
            assert value["passing"] == 2400 and value["false_stops"] == 0
            return value
        if name == "arm64":
            return arm_replay(folder, work, args, results)
        return call(
            {
                "launch": "link_replay",
                "entry": "workflow_checks",
                "commission": "commission_checks",
                "display": "display_checks",
                "patch31": "patch31_checks",
                "patch322": "patch322",
                "bench32": "bench32",
                "recorder32": "recorder32",
                "precision32": "precision32",
                "table32": "table32",
                "motion32": "motion32",
                "extra32": "extra32",
                "safety32": "safety32",
                "budget32": "budget32",
                "web": "web_checks",
                "geometry": "geometry_checks",
                "vision": "vision_checks",
                "rings": "rings_replay",
                "stack_field": "stack_field",
            }[name],
            folder,
        )

    def save():
        summary["gates"] = evaluate(results)
        summary["outside"] = [k for k, v in summary["gates"].items() if not v["ok"]]
        summary["elapsed_s"] = round(time.monotonic() - start, 3)
        summary["full_suite"] = not failed and summary["passed"][: len(STAGES)] == list(STAGES)
        summary["all_requested_gates"] = (
            not failed and not summary["outside"] and summary["full_suite"]
        )
        write(dest / "summary.json", summary)

    save()
    for i, name in enumerate(steps, 1):
        t0 = time.monotonic()
        folder = dest / name
        folder.mkdir()
        print(f"{i:02d}/{len(steps)} {name}", flush=True)
        try:
            data = stage(name, folder)
            write(folder / "result.json", data)
            results[name] = data
            summary["passed"].append(name)
        except Exception as exc:
            failed[name] = f"{type(exc).__name__} {exc}"
            (folder / "error.txt").write_text(traceback.format_exc(), "utf8")
            traceback.print_exc()
        summary["wall_seconds"][name] = round(time.monotonic() - t0, 3)
        save()
        print("FAIL" if name in failed else "DONE", name, summary["wall_seconds"][name], flush=True)
    print("Stages", len(results), "/", len(steps), "outside gates", summary["outside"], flush=True)
    # Never remove a caller-supplied directory. Windows retains loaded DLLs
    # until process exit, so keep that scratch area in the OS temp directory.
    if os.name != "nt":
        shutil.rmtree(work)
    if failed:
        return 1
    if args.strict and summary["outside"]:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
