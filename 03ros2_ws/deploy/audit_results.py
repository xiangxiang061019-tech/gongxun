"""Recompute the important release statistics from archived rows using only Python."""

from __future__ import annotations
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
from itertools import product

from qualify import STAGES, evaluate, source_hash, harness_hash

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "validation"


def check(test, description):
    if not test:
        raise ValueError("数据不一致 " + description)


def same(a, b, key, tolerance=1.0e-8):
    check(math.isclose(a, b, rel_tol=0.0, abs_tol=tolerance), f"{key} {a} / {b}")


def read(name):
    return json.loads((EVIDENCE / name).read_bytes())


def table(name):
    reader = gzip.open if str(name).endswith(".gz") else open
    with reader(EVIDENCE / name, "rt", newline="", encoding="utf8") as f:
        return list(csv.DictReader(f))


def percentile(values, pct=99):
    v = sorted(values)
    t = (len(v) - 1) * pct / 100
    i = int(t)
    return v[i] + (t - i) * (v[math.ceil(t)] - v[i])


def inputs(rows, full=True):
    fields = "case stack_dz truth_mm estimated_mm white dx dy yaw ring_px".split()
    if full:
        fields.extend(("ring1", "ring2", "ring3"))
    data = [[round(float(r[k]), 10) for k in fields] for r in rows]
    return hashlib.sha256(json.dumps(data, separators=(",", ":")).encode("ascii")).hexdigest()


def stack(rows):
    values = [float(r[f"abs{i}"]) for r in rows for i in (1, 2, 3)]
    check(len(values) == 600, "二层落点数量")
    return dict(p99=percentile(values), maximum=max(values))


def stack_delta(name, file, label):
    old, new = table("comparison/v31/" + name + "/" + file), table(name + "/" + file)
    first = label == "bench"
    frozen = inputs(old, first)
    check(inputs(new, first) == frozen, "两层对比场景")
    delta = dict(before=stack(old), after=stack(new), scenario_sha256=frozen)
    if not first:
        same_plant = table("stack_field/field-optics-v31.csv")
        pairs = table("stack_field/field-pixels.csv")
        check(
            inputs(new) == inputs(same_plant)
            and len(pairs) == 200
            and len({p["v31"] for p in pairs}) == 200
            and all(
                int(p["case"]) == i and len(p["v31"]) == 64 and p["v31"] == p["v32"]
                for i, p in enumerate(pairs)
            ),
            "同一底盘、首层与二层图像",
        )
        delta.update(
            old_estimator_on_current_plant=stack(same_plant),
            paired_input_sha256=inputs(new),
            paired_images=200,
            changed_first_layer=sum(
                a[k] != b[k] for a, b in zip(old, new) for k in ("ring1", "ring2", "ring3")
            ),
        )
    return delta


def paired():
    return dict(
        bench=stack_delta("stack", "stack.csv", "bench"),
        field=stack_delta("stack_field", "field-stack.csv", "field"),
    )


def visual(result):
    rings = table("rings/rings.csv")
    check(len(rings) == 576, "三环回放数量")
    for key, stat in result["rings"].items():
        two, frame = key.split("_")
        rows = [r for r in rings if (r["missing"] != "0") == (two == "two") and r["frame"] == frame]
        check(stat["count"] == len(rows), key)
        real, hidden = [], []
        for row in rows:
            for i, k in enumerate(("left_px", "mid_px", "right_px"), 1):
                (hidden if i == int(row["missing"]) else real).append(float(row[k]))
        same(percentile(real + hidden), stat["p99_px"], key)
        same(max(real + hidden), stat["maximum_px"], key)
        if hidden:
            same(percentile(hidden), stat["predicted_p99_px"], key)
            same(percentile(real), stat["measured_p99_px"], key)
    comparison = paired()
    check(comparison == read("comparison/paired.json"), "二层对比汇总")
    paired_data = result["stack_field"]["paired_optical"]
    check(paired_data["pairs"] == 200 and paired_data["matched_pixels"], "同像素二层对照")
    for k, data in comparison["field"]["old_estimator_on_current_plant"].items():
        same(data, paired_data["legacy"]["abs"][k], "同像素二层 " + k)
    for label, name in (("bench", "stack"), ("field", "stack_field")):
        for k, value in comparison[label]["after"].items():
            same(result[name]["abs"][k], value, label)
    for key in ("onset", "shutter"):
        reference = None
        for prefix, row in [(key, result[key]), ("arm64", result["arm64"][key])]:
            raw = table(prefix + "/" + row["csv"])
            # Exposure phase, scene, signed motion, action and timestamp
            keys = "color z phase sign frames tick_ms reason to_center_ms to_submit_ms".split()
            actual = [tuple(r[k] for k in keys) for r in raw]
            check(len(raw) == 3600 and (reference is None or actual == reference), "NEON " + key)
            reference = actual
            quiet = [r for r in raw if r["sign"] == "0"]
            check(
                len(quiet) == 1200 and not any(r["to_submit_ms"] or r["reason"] for r in quiet), key
            )
            times = [float(r["to_submit_ms"]) for r in raw if r["sign"] != "0"]
            check(len(times) == 2400 and sum(t <= 22 for t in times) == row["passing"], key)
            same(percentile(times), row["p99"], key, 1.0e-6)
            same(max(times), row["maximum"], key, 1.0e-6)
        wall_rows = table(key + "/wall.csv")
        report = result[key]["wall"]
        check(len(wall_rows) == report["trigger_frames"] == 2400, key + " wall")
        compare_keys = ("color", "z", "phase", "sign", "to_center_ms")
        nonzero = [r for r in raw if r["sign"] != "0"]
        for q, w in zip(nonzero, wall_rows):
            check(all(q[k] == w[k] for k in compare_keys), key + " wall pair")
        decode = [int(r["decode_ns"]) / 1e6 for r in wall_rows]
        decision = [int(r["process_ns"]) / 1e6 for r in wall_rows]
        check(min(decode + decision) > 0, key + " clock")
        totals = [
            float(r["to_center_ms"]) + d + p + result[key]["shutter_ms"] / 2
            for r, d, p in zip(wall_rows, decode, decision)
        ]
        for field, samples in (
            ("decode_ms", decode),
            ("process_ms", decision),
            ("model_plus_cpu_ms", totals),
        ):
            stat = report[field]
            same(stat["median"], statistics.median(samples), key)
            same(stat["p99"], percentile(samples), key)
            same(stat["max"], max(samples), key)
        check(
            report["misses"] == sum(t > 22 for t in totals) == 2400 - report["within22"],
            key + " misses",
        )
    control = result["onset"]["control"]
    if control["available"]:
        check(
            control["stationary_trials"] == 36
            and control["frames"] == 648
            and control["stops_precise"] == 0
            and control["stops_fast"] == len(control["control_events"]),
            "精确解码对照",
        )


def commission_rest32(result):
    trials = result["commission"]["table"]["picks"]
    check(
        len(trials) == 6
        and {(r["height"], r["color"]) for r in trials}
        == {(h, c) for h in (40, 89.98) for c in (1, 5, 6)},
        "试抓工况",
    )
    for trial in trials:
        stopped = (trial["height"], trial["color"]) == (40, 1)
        check(
            trial["moves"] == len(trial["short_drop"]) == 1 + int(stopped)
            and trial["recoveries"] == int(stopped)
            and ("切向运动" in trial["stop"] if stopped else not trial["stop"])
            and trial["fit_rms_px"] < 2
            and trial["contact_error_mm"] < 1.2,
            "试抓联锁与夹点",
        )
        check(
            len(trial["axis_hover"]) <= trial["moves"]
            and all(
                z >= 75
                and z * 100 > end == round(100 * (trial["height"] + 18.0))
                and max(abs(dx), abs(dr)) <= 5
                for z, end, dx, dr in trial["axis_hover"]
            ),
            "试抓对准后单轴悬停",
        )
        stamps = trial["post_stop"]
        check(len(stamps) == (7 if stopped else 0), "试抓状态帧数")
        if not stopped:
            continue
        ns, ms, z, decision = zip(*stamps)
        check(
            100000000 < ns[0] <= 120000000
            and all(b - a == 20000000 for a, b in zip(ns, ns[1:]))
            and all((b - a) & 0xFFFFFFFF == 20 for a, b in zip(ms, ms[1:]))
            and all(0 <= n <= 0xFFFFFFFF for n in ms)
            and max(z) - min(z) <= 35
            and min(z) >= 3965
            and max(z) <= 5835
            and all(k is False for k in decision[:-1])
            and decision[-1] is True,
            "试抓短降撤销后双时钟静止复核",
        )


def inspect_handoff(result):
    rows = table("commission/handoff.csv")
    detail = result["commission"]["handoff"]
    expected = {
        (gate, z, x, r, phase, ack)
        for gate in (75, 85, 100)
        for z, x, r in (
            [(z, x, r) for z in (6, 66) for x, r in ((70, 53.13), (20, 90), (70, 126.87))]
            + [(109, 20, 198)]
        )
        for phase in range(20)
        for ack in (range(2, 10) if z == 109 else (4,))
    }
    keys = ("gate_mm", "z_mm", "x_mm", "r_deg", "phase_ms", "ack_ms")
    check(
        len(rows) == detail["total"] == len(expected) == 840
        and {tuple(float(r[k]) for k in keys) for r in rows} == expected,
        "收臂交接时序",
    )
    loss = 0
    for r in rows:
        done, release, first, start, end = (
            int(r[k]) for k in ("done_ms", "release_ms", "x4_ms", "lost_from_ms", "lost_to_ms")
        )
        check(
            0 < first <= release <= done and (start == end == 0 or first <= start <= end < release),
            "交接后不得失去行车许可",
        )
        loss += bool(start)
    check(
        loss == detail["unsafe_x_only"] == 0 and detail["lost_after_release"] == 0,
        "V6.2 提前交接许可",
    )


def strip_inputs32(name, rows):
    import struct

    ref = read(name + "/strip-inputs.json")
    dirs = ref["directions"]
    lens = ref["camera"]
    basis = [
        v for i in range(192) for v in (math.cos(math.tau * i / 192), math.sin(math.tau * i / 192))
    ]
    # Projection maps levelled virtual pixels (square pitch at 440) to
    # native pixels (fx=440, fy=424). Compare each inverse matrix directly
    # rather than assuming matching BLAS rounding between two platforms.
    cam = [
        1 / 440,
        0,
        -74.75 / 440,
        0,
        1 / 440,
        -56.5 / 440,
        0,
        0,
        1,
        440,
        424,
        74.75,
        56.5,
        -0.08,
        0.07,
        0.0007,
        -0.0015,
        0.003,
    ] + [0] * 7
    check(
        len(dirs) == 384
        and len(lens) == 25
        and all(abs(x - y) < 1e-12 for x, y in zip(dirs + lens, basis + cam)),
        "窄窗射线和标定输入",
    )
    sha = hashlib.sha256(struct.pack("<384d", *dirs)).hexdigest()
    for r in rows:
        k = int(r["offset"])
        side = int(r["side"])
        radius = int(r["radius"])
        check(0 <= k < 8 and side in (0, 1, 2, 3) and radius in (18, 23, 30, 37), "窄窗输入范围")
        pos = radius + 6 + (-0.75, -0.05, 0, 0.005, 0.25, 0.9, 1.1, 2)[k]
        x = (2 + pos if side == 0 else 112 - pos if side == 1 else 57.125) + int(r["left"])
        y = (2 + pos if side == 2 else 103 - pos if side == 3 else 53.75) + int(r["top"])
        data = struct.pack(
            "<8d", x, y, x, y, radius, 60 / (203.62 * radius), int(r["left"]), int(r["top"])
        )
        if int(r["brown"]):
            data += struct.pack("<25d", *lens)
        check(
            r["camera_sha256"] == hashlib.sha256(data).hexdigest()
            and r["directions_sha256"] == sha,
            "窄窗采样状态",
        )
    return dirs, lens


def strip_pair32(result):
    import struct

    a, b = table("wrist/strips.csv"), table("humble/strips.csv")
    host = strip_inputs32("wrist", a)
    guest = strip_inputs32("humble", b)
    machine = read("humble/narrow31.json")
    check(
        machine["bit_equal_calls"] == 2048
        and machine["architecture"] == "aarch64"
        and not machine["hardware"]
        and machine["source_sha256"] == source_hash()
        and machine["harness_sha256"] == harness_hash()
        and machine["v31_kernel_sha256"] == read("wrist/result.json")["v31_kernel_sha256"],
        "ARM64 两版窄窗采样核",
    )
    keys = ("side", "offset", "padding", "brown", "radius", "alignment", "left", "top")
    visible = sum(int(r["support"]) > 0 for r in b)
    check(
        len(a) == len(b) == 1024
        and machine["edges"] == dict(cases=1024, visible=visible, clipped=1024 - visible),
        "ARM64 窄窗覆盖",
    )
    maxima = [0.0, 0.0, 0.0]
    same_output = 0
    directions = set()
    for x, y in zip(a, b):
        check(
            all(x[k] == y[k] for k in (*keys, "pixels_sha256", "support")),
            "ARM64 窄窗输入与支持数",
        )
        directions.add((x["directions_sha256"], y["directions_sha256"]))
        values = []
        for r in (x, y):
            abc = [float(r[k]) for k in ("dx", "dy", "dr")]
            check(
                all(math.isfinite(v) for v in abc)
                and hashlib.sha256(struct.pack("<3d", *abc)).hexdigest() == r["output_sha256"],
                "ARM64 窄窗浮点与摘要",
            )
            values.append(abc)
        same_output += x["output_sha256"] == y["output_sha256"]
        for i in range(3):
            maxima[i] = max(maxima[i], abs(values[0][i] - values[1][i]))
    check(len(directions) == 1 and max(maxima) < 1e-4, "ARM64 窄窗坐标差")
    return dict(
        cases=len(a),
        same_output=same_output,
        differences=len(a) - same_output,
        max_px=maxima,
        camera_max=max(abs(x - y) for x, y in zip(host[1], guest[1])),
        direction_max=max(abs(x - y) for x, y in zip(host[0], guest[0])),
        direction_hashes=list(next(iter(directions))),
    )


def strip32(result):
    lens = read("wrist/result.json")
    rows = table("wrist/strips.csv")
    cases = product(range(4), range(8), (0, 1, 7, 67), (0, 1), (18, 23, 30, 37))
    check(len(rows) == lens["edges"]["cases"] == 1024, "窄窗边界覆盖")
    visible = 0
    for i, (r, key) in enumerate(zip(rows, cases)):
        check(
            tuple(int(r[c]) for c in ("side", "offset", "padding", "brown", "radius")) == key
            and int(r["alignment"]) == i % 16
            and (int(r["left"]), int(r["top"])) == ((32, 16) if i % 3 else (0, 0)),
            "窄窗边界工况",
        )
        support = int(r["support"])
        checked = bytes.fromhex(r["output_sha256"])
        check(
            (not support or 66 <= support <= 192)
            and len(checked) == 32
            and (support or checked == hashlib.sha256(bytes(24)).digest()),
            "窄窗有效半径",
        )
        visible += int(support > 0)
    check(
        0 < visible == lens["edges"]["visible"] < 1024
        and 1024 - visible == lens["edges"]["clipped"]
        and lens["v31_kernel_sha256"]
        == "79764e556e4e389b36d1e260a5402db668cb2c14d6acaadf0e0028a8c4d9bcf4"
        and lens["bit_equal_calls"] == 2 * lens["frames"] + 2 * len(rows) + 6,
        "窄窗逐字节复核",
    )
    timing = table("wrist/paired-cost.csv")
    cost = lens["cost"]
    check(
        len(timing) == cost["pairs"] == 192
        and cost["calls"] == 32 * 192
        and {(int(r["color"]), int(r["index"])) for r in timing}
        == set(product(range(1, 7), range(32)))
        and all(
            int(r["calls"]) == 32 and int(r["v31_ns"]) > 0 and int(r["v32_ns"]) > 0 for r in timing
        ),
        "窄窗两版配对",
    )
    for src, dst in (("v31_ns", "old_us"), ("v32_ns", "new_us")):
        same(statistics.median(int(r[src]) for r in timing) / 32000, cost[dst], "窄窗配对计时")


def compare_decode(result):
    """Compare full/partial on each architecture, down to phase, sign and frame."""
    strip32(result)
    strip_pair32(result)
    prefix = "comparison/full_frame/"
    lens = read("wrist/result.json")
    brown = table("wrist/brown.csv")
    check(lens["source_sha256"] == source_hash() and not lens["hardware"], "倾斜镜头源码")
    columns = ("pose", "color", "z", "sign", "frame")
    cases = product(range(7), range(1, 7), (40.0, 89.98), (-1, 1), range(-3, 5))
    check(
        len(brown) == lens["frames"] == 1344
        and {tuple(float(r[k]) for k in columns) for r in brown} == set(cases),
        "镜头工况",
    )
    visible = [r for r in brown if int(r["pose"]) < 5]
    clipped = [r for r in brown if int(r["pose"]) >= 5]
    check(
        len(visible) == lens["visible"] == 960 and len(clipped) == lens["clipped"] == 384,
        "截边工况",
    )
    check(
        all(not r["tangent_px"] and not r["bottom_px"] and int(r["radii"]) == 0 for r in clipped),
        "截边拒绝",
    )
    check(all(r["tangent_px"] and r["bottom_px"] for r in visible), "完整边缘")
    check(
        min(int(r["radii"]) for r in visible) == lens["min_radii"]
        and min(int(r["chords"]) for r in visible) == lens["min_chords"],
        "支持数",
    )
    check(
        max(float(r["max_channel_error"]) for r in brown)
        == lens["max_channel_error"]
        == lens["different_estimates"]
        == 0,
        "颜色及测量一致性",
    )
    ctl = result["onset"]["control"]
    check(ctl["window_pixels"] == 312 * 312 * 648 and ctl["window_max_error"] == 0, "局部颜色插值")
    for key in ("onset", "shutter"):
        full = read(prefix + key + "/result.json")
        check(
            full["decoder"] == "DirectMJPEG TurboJPEG flags=0"
            and result[key]["decoder"] == "libjpeg-turbo partial ISLOW",
            "解码路径",
        )
        for group in (key, "arm64"):
            name = group + "/" + (result[key] if group == key else result[group][key])["csv"]
            curr = table(name)
            prev = table(prefix + name)
            fields = "color z phase sign frames tick_ms reason to_center_ms to_submit_ms".split()
            check(
                len(curr) == len(prev) == 3600
                and all(all(a[k] == b[k] for k in fields) for a, b in zip(curr, prev)),
                "整帧与局部触发一致 " + name,
            )
        old = table(prefix + key + "/wall.csv")
        sums = [
            float(r["to_center_ms"])
            + full["shutter_ms"] / 2
            + (int(r["decode_ns"]) + int(r["process_ns"])) / 1e6
            for r in old
        ]
        check(
            len(sums) == 2400 and sum(t <= 22 for t in sums) == full["wall"]["within22"],
            "旧解码耗时",
        )
        same(max(sums), full["wall"]["model_plus_cpu_ms"]["max"], "旧解码耗时")
    return prefix


def camera_pipeline(result, prefix=""):
    """Keep the paced experiment separate from the assumed delivery budgets."""
    data = read(prefix + "pipeline/result.json")
    rows = table(prefix + "pipeline/pipeline.csv")
    expected = read(prefix + "summary.json")["source_sha256"] if prefix else source_hash()
    check(data["source_sha256"] == expected and not data["hardware"], "60 Hz 实际进程与线程")
    if not prefix:
        check(
            data["jpeg_static_sha256"]
            == result["shutter"]["jpeg_static_sha256"]
            == result["onset"]["jpeg_static_sha256"],
            "JPEG 静态库摘要",
        )
    check(data["decoder"] == read(prefix + "shutter/result.json")["decoder"], "测时解码后端")
    check(data["decoder_sha256"] == result["shutter"]["decoder_sha256"], "解码库摘要")
    check(data["exposure_ms"] == 4 and data["hz"] == 60, "曝光模型")
    check(data["trials"] == len(rows) == 3600 and data["phases"] == list(range(100)), "送帧试验数")

    def trial_key(row):
        return int(row["color"]), float(row["z"]), int(row["phase"]), int(row["sign"])

    conditions = set(product(range(1, 7), (40.0, 89.98), range(100), (-1, 0, 1)))
    check({trial_key(r) for r in rows} == conditions, "送帧工况")
    ref = {trial_key(r): r for r in table("shutter/onset_4ms.csv")}
    counts = {}
    totals = []
    parts = {name: [] for name in ("center_ns", "feed_delay_ns", "handoff_ns", "decision_ns")}
    paired = 0
    for row in rows:
        k = trial_key(row)
        status = row["outcome"]
        stops = int(row["stops"])
        counts[status] = counts.get(status, 0) + 1
        if not k[-1]:
            check(
                (stops == 1 and status == "false_stop")
                or (stops == 0 and status in ("incomplete", "quiet")),
                "静止联锁",
            )
            if status == "quiet":
                check(int(row["observed"]) == 18, "静止帧完整")
            continue
        if status not in ("pass", "late"):
            check(
                (stops == 1 and status in ("fail_safe", "early"))
                or (stops == 0 and status == "missing"),
                "保护触发",
            )
            continue
        dt = float(row["latency_ms"])
        check(stops == 1 and dt >= 0 and status == ("pass" if dt <= 22 else "late"), "提交时限")
        check(row["reason"] in ("顶缘切向运动", "底缘切向运动"), "运动证据")
        totals.append(dt)
        for name in parts:
            parts[name].append(int(row[name]) / 1e6)
        same(sum(v[-1] for v in parts.values()) + 2, dt, "送帧到 STOP 时间守恒")
        if (
            abs(parts["center_ns"][-1] - float(ref[k]["to_center_ms"])) <= 0.000001
            and row["reason"] == ref[k]["reason"]
        ):
            paired += 1
    check(
        counts == data["outcomes"] and data["motion"] == 2400 and data["still"] == 1200, "墙钟结果"
    )
    check(
        counts.get("pass", 0) == data["within_22"]
        and counts.get("quiet", 0) == data["quiet_complete"]
        and counts.get("false_stop", 0) == data["false_stops"],
        "实送帧计数",
    )
    for stat, values in [
        (data["latency_ms"], totals),
        *((data["components_ms"][name], arr) for name, arr in parts.items()),
    ]:
        same(stat["median"], statistics.median(values), "管线中位")
        same(stat["p99"], percentile(values), "管线 P99")
        same(stat["maximum"], max(values), "管线峰值")
    for field, key in (
        ("sent", "submitted_frames"),
        ("observed", "visited_frames"),
        ("dropped", "total_drops"),
        ("busy", "busy_drops"),
    ):
        check(sum(int(r[field]) for r in rows) == data[key], field)
    print(
        data["decoder"],
        "60 Hz paced probe: within 22 ms",
        data["within_22"],
        "/ 2400, still complete",
        data["quiet_complete"],
        "/ 1200, same motion frame/reason",
        paired,
        "/",
        len(totals),
        flush=True,
    )


def event_pair32(result):
    """Match all 14 seed matrices to the separately rerun frozen V3.1 host."""
    prefix = "comparison/v31/"
    prior = read(prefix + "summary.json")
    frozen = {k: read(prefix + k + "/result.json") for k in STAGES[:20]}
    check(
        prior["source_sha256"]
        == "efb66267c5f25051ec96e9cb5ed20ab256c91c409201d1795da93a74856aa56d",
        "V3.1 工作空间版本",
    )
    old = evaluate(frozen)
    # This gate was introduced in V3.2 and covers a different wire schema.
    check(
        not old.pop("v32_peer_bytes")["ok"]
        and old == prior["gates"]
        and [k for k, v in old.items() if not v["ok"]] == prior["outside"],
        "原版门槛清单",
    )
    src = frozen["matches"]
    dst = result["matches"]
    check(src.keys() == dst.keys() and len(src) == 7, "事件模型分组")
    summary = {}
    equal = "seed code z zone picks raw_windows transfers jaws phase_s tray_r gate".split()

    def series(v):
        return {
            k: round(fn(v), 6)
            for k, fn in (
                ("min", min),
                ("median", statistics.median),
                ("mean", statistics.mean),
                ("max", max),
            )
        }

    for group in src:
        for z in ("40.0", "89.98"):
            name = f"matches/{group}/match-{float(z):g}.csv"
            a = table(prefix + name)
            b = table(name)
            check(len(a) == len(b) == 1296, "事件模型配对数量")
            item = {}
            times = []
            for version, events, stats in (("V3.1", a, src[group][z]), ("V3.2", b, dst[group][z])):
                metrics = {
                    k: values32(events, k)
                    for k in ("drive", "axes", "grip", "wait", "overlap", "elapsed")
                }
                metrics["other"] = [
                    round(t - d - x - g - w + o, 6) for d, x, g, w, o, t in zip(*metrics.values())
                ]
                check(
                    min(metrics["other"]) > 0 and stats["n"] == stats["strict"] == 1296,
                    "事件模型时间分解",
                )
                item[version] = {k: series(v) for k, v in metrics.items()}
                times.append(metrics["elapsed"])
                for k, v in stats["means"].items():
                    same(statistics.mean(metrics[k]), float(v), "事件模型均值 " + k, 0.000501)
                same(max(metrics["elapsed"]), stats["peak"], "事件模型最慢", 1.0e-6)
                same(statistics.median(metrics["elapsed"]), stats["median"], "事件模型中位", 1.0e-6)
            for i, (before, after) in enumerate(zip(a, b)):
                check(
                    int(before["seed"]) == i
                    and all(before[k] == after[k] for k in equal)
                    and before["picks"] == "".join(before["code"].split("+")[::2])
                    and int(after["tray_landings"]) == 24,
                    "事件模型配对条件",
                )
            item["saving_s"] = series([x - y for x, y in zip(*times)])
            item["faster"] = sum(x > y for x, y in zip(*times))
            summary[group + "_" + z] = item
    return summary


def movement(result):
    circuits = table("drive/circuits.csv")
    check(len(circuits) == 4320, "整场圈数")
    factors = set(
        product(
            ("default", "layer92"),
            (1, 2),
            (0.0, 2.46, 2.5),
            (20, 30, 40, 50, 60, 65),
            (93, 94, 95, 96),
            (-35, 0, 35),
        )
    )
    for scale, stat in result["drive"].items():
        group = [r for r in circuits if float(r["scale"]) == float(scale)]
        conditions = {
            (
                r["layout"],
                int(r["zone"]),
                float(r["mount_deg"]),
                int(r["delay_ms"]),
                int(r["eff_pct"]),
                int(r["drift_mrad_s"]),
            )
            for r in group
        }
        check(conditions == factors and len(group) == 864, "工况 " + scale)
        check(
            all(
                int(r["rc"]) == float(r["false_stops"]) == 0
                and all(float(r[f"leg{i}_s"]) > 0 for i in range(1, 9))
                for r in group
            ),
            "到达和误停 " + scale,
        )
        gap = min(float(r["gap_bound_mm"]) for r in group)
        check(gap > 0 and stat["collisions"] == stat["false_stops"] == 0, "净空 " + scale)
        same(gap, stat["min_gap_bound_mm"], scale, 1e-6)
    audit = table("geometry/wheels.csv")
    wheels = result["geometry"]["wheel"]
    check(
        len(audit) == wheels["segments"]
        and sum(int(r["samples"]) for r in audit) == wheels["wheel_instants"],
        "轮速采样",
    )
    same(max(float(r["rpm"]) for r in audit), wheels["peak_rpm"], "转速")
    same(max(float(r["rpmps"]) for r in audit), wheels["peak_rpm_s"], "加速度")
    for key, cases in result["matches"].items():
        check(set(cases) == {"40.0", "89.98"}, key)
        for z, stat in cases.items():
            rows = table(f"matches/{key}/match-{float(z):g}.csv")
            check(len(rows) == 1296 and {int(r["seed"]) for r in rows} == set(range(1296)), key)
            for r in rows:
                check(
                    r["picks"] == "".join(r["code"].split("+")[::2]) and float(r["z"]) == float(z),
                    key,
                )
                check((r["raw_windows"], r["transfers"], r["jaws"]) == ("6", "24", "48"), key)
                same(float(r["start_s"]), stat["start_s"], key)
                same(
                    float(r["gate"]),
                    75.0
                    if key == "ring_orders"
                    else float(key.removeprefix("patched").removeprefix("gate")),
                    key,
                )
            values = [float(r["elapsed"]) for r in rows]
            same(statistics.median(values), stat["median"], key, 1e-6)
            same(max(values), stat["peak"], key, 1e-6)
            for n in (168, 180):
                check(sum(t > n for t in values) == stat["over" + str(n)], key)


def docking(result):
    study = read("comparison/dock/result.json")
    verify = read("comparison/dock/verification.json")
    check(verify["source_sha256"] == study["source_sha256"], "停靠点测试版本")
    for filename, digest in verify["paired_csv"].items():
        key = Path(filename)
        check(not key.is_absolute() and ".." not in key.parts and key.suffix == ".csv", "配对路径")
        check(
            hashlib.sha256((EVIDENCE / key).read_bytes()).hexdigest() == digest,
            "配对文件 " + filename,
        )
    check(sum(n.startswith("matches/") for n in verify["paired_csv"]) == 14, "参考组文件数量")
    for k, filename in [
        ("parameterized_fixture", "match_replay.py"),
        ("dock_check", "dock_check.py"),
    ]:
        check(
            hashlib.sha256((ROOT / "tests" / filename).read_bytes()).hexdigest() == verify[k],
            "停靠对照 " + filename,
        )
    check(study["source_sha256"] == source_hash() and study["hardware"] is False, "停靠点来源")
    check(
        study["reference_mm"] == 2135 and study["dock_mm"] == 2080 and study["x_max_mm"] == 77.4,
        "停靠点",
    )
    for k in ("", "reference_"):
        x, dock = study[k + "extension_mm"], study["reference_mm" if k else "dock_mm"]
        same(dock + study["axis_offset_mm"] + study["jaw_mm"] + x, study["pocket_mm"], "转盘触点")
        check(0 < x < study["x_max_mm"], "触点行程")
    check(study["profiles"].keys() == result["matches"].keys(), "停靠点计时组")
    for name, records in study["profiles"].items():
        check(set(records) == {"40.0", "89.98"}, "停靠抓高")
        for height, record in records.items():
            suffix = f"{name}/match-{float(height):g}.csv"
            a = table("matches/" + suffix)
            b = table("comparison/dock/" + suffix)
            stat = record["stats"]
            check(len(a) == len(b) == stat["n"] == stat["strict"] == 1296, suffix)
            keys = "seed code z zone picks raw_windows transfers jaws phase_s start_s tray_r gate".split()
            check(all(all(x[k] == y[k] for k in keys) for x, y in zip(a, b)), "停靠配对 " + suffix)
            values = [float(x["elapsed"]) for x in b]
            same(statistics.median(values), stat["median"], suffix)
            same(max(values), stat["peak"], suffix)
            worst = b[values.index(max(values))]
            check(
                worst["code"] == stat["worst"]["code"]
                and int(worst["seed"]) == stat["worst"]["seed"],
                suffix,
            )
            for n in (168, 180):
                check(sum(t > n for t in values) == stat["over" + str(n)], suffix)
            for key in ("elapsed", "drive", "axes", "grip", "wait", "overlap"):
                diffs = [round(float(y[key]) - float(x[key]), 5) for x, y in zip(a, b)]
                for comp, fn in zip(
                    record["delta_s"][key], (min, statistics.median, max), strict=True
                ):
                    same(fn(diffs), comp, key + " " + suffix)


def latency(result):
    checks = (
        (
            "timing/kernel-timing.csv",
            "narrow_ns",
            3000,
            result["timing"]["narrow_ms"],
            "p99",
            "max",
            150000,
        ),
        (
            "geometry/sdf-timing.csv",
            "wall_ns",
            8000,
            result["geometry"]["sdf"],
            "p99_ms",
            "max_ms",
            100000,
        ),
    )
    for name, field, n, stat, key, worst, limit in checks:
        values = [int(r[field]) for r in table(name)]
        check(len(values) == n == stat["calls"] and min(values) > 0, name)
        same(percentile(values) / 1e6, stat[key], name)
        same(max(values) / 1e6, stat[worst], name)
        check(sum(t >= limit for t in values) == stat[f"over_{limit // 1000}us"], name)
    rows = table("launch/launch.csv")
    check(len(rows) == 1004, "发车总数")
    study = result["launch"]
    check(
        study["phases"] == 500 and study["ack_loss_replay"] and study["ack_reordering"], "应答重试"
    )
    check([int(r["run_id"]) for r in rows] == list(range(1, 1005)), "发车局号")
    check(len(study["negative"]) == len(study["patched_negative"]) == 12, "拒绝用例")
    check(
        study["cadence"]["diag_ticks"] == [646, 680, 850, 1350]
        and study["cadence"]["new_after_ack"]
        and not study["cadence"]["extra_after_duplicate_or_nak"]
        and study["cadence"]["precision_refresh"] == 1,
        "诊断周期",
    )
    check(study["preempt_after_ack_check"] == [[644, 647], [659, 662], [849, 852]], "应答竞争")
    trials = table("launch/gate-ack.csv")
    check(
        len(trials) == 1000 and [int(r["run_id"]) for r in trials] == list(range(1007, 2007)),
        "丢包局号",
    )
    # Both historical launch columns now run the unmodified V6.2. Verify
    # their identical stimuli and outputs, including the phase sweep.
    for sample in rows, trials:

        def paired_launch(flag):
            return [
                {k: v for k, v in row.items() if k not in ("patched", "run_id")}
                for row in sample
                if row["patched"] == str(flag)
            ]

        check(paired_launch(False) == paired_launch(True), "相同固件复测")
        check(all(float(r["launch_ms"]) < 120 and r["flyby"] == "True" for r in sample), "发车上界")
    check(
        {r["mode"] for r in study["retry_rejections"]}
        == {
            "wrong_early",
            "veto",
            "not_stopped",
            "bad_reply",
            "wrong_final",
            "old_diag",
            "no_diag",
            "no_ack",
        }
        and len(study["retry_rejections"]) == 8
        and all(
            r["zero"] == 1 and not r["begin"] and 2 <= r["packets"] <= 4 and r["reason"]
            for r in study["retry_rejections"]
        ),
        "重传故障拒绝",
    )
    for patched in (False, True):
        group = [
            r
            for r in rows
            if r["patched"] == str(patched)
            and r["lost_ack"] == "False"
            and r["ack_delay_ms"] == "1"
        ]
        check(sorted(int(r["phase_ms"]) for r in group) == list(range(500)), "发车相位")
        check(
            all(
                int(r["zone"]) == 1 + int(r["phase_ms"]) % 2
                and float(r["limit"]) == (75.0, 85.0, 100.0, 93.75)[int(r["phase_ms"]) % 4]
                and int(r["epoch"]) == (1 if int(r["phase_ms"]) % 3 == 0 else 16)
                and r["route"].startswith(r["zone"] + "-")
                for r in group
            ),
            "启动布局、门槛与代次",
        )
        extra = [
            r
            for r in rows
            if r["patched"] == str(patched)
            and (r["lost_ack"] != "False" or r["ack_delay_ms"] != "1")
        ]
        check(
            [
                (int(r["ack_delay_ms"]), r["lost_ack"], int(r["phase_ms"]), float(r["launch_ms"]))
                for r in extra
            ]
            == [(22, "False", 255, 115), (1, "True", 255, 119)],
            "清零应答异常",
        )
        retry = study["gate_reference"][int(patched)]
        check(
            retry["patched"] == patched
            and retry["run_id"] == 1005 + int(patched)
            and retry["post_ack_ns"] == 2302084
            and retry["launch_ms"] == 103
            and retry["phase_ms"] == 255
            and retry["limit"] == 93.75
            and retry["refresh"]
            and retry["lost_gate_ack"]
            and not retry["lost_zero_ack"]
            and retry["gate_packets"] == 3
            and retry["flyby"],
            "同相位复测",
        )
        loss = [r for r in trials if r["patched"] == str(patched)]
        check(len(loss) == len(group) == 500, "丢包试验圈数")
        for one, normal in zip(loss, group):
            check(
                all(
                    one[k] == normal[k]
                    for k in ("route", "zone", "phase_ms", "limit", "epoch", "zero_ms")
                )
                and one["lost_gate_ack"] == "True"
                and one["lost_zero_ack"] == "False"
                and int(one["gate_packets"]) == 2 + int(one["refresh"] == "True")
                and int(one["post_ack_ns"]) > 0,
                "应答后新快照",
            )
        times = [float(r["launch_ms"]) for r in loss]
        check(
            study["lost_gate_ack"]["patched" if patched else "original"]
            == dict(
                min=min(times),
                median=statistics.median(times),
                max=max(times),
                below120=sum(t < 120 for t in times),
                refreshed=sum(r["refresh"] == "True" for r in loss),
                min_post_ack_ns=min(int(r["post_ack_ns"]) for r in loss),
            ),
            "丢应答相位统计",
        )
        accepted = ["launch"] if patched else ["zero", "sync", "launch"]
        for name in accepted:
            stat = result["launch"]["patched" if patched else name]
            times = [float(r[name + "_ms"]) for r in group]
            check(
                dict(
                    min=min(times),
                    median=statistics.median(times),
                    max=max(times),
                    below120=sum(t < 120 for t in times),
                )
                == stat,
                name,
            )
    vis = table("display/qr-latency.csv")
    check(len(vis) == result["display"]["votes"] == 12, "扫码局数")
    same(
        max(float(r["publish_to_raster_ms"]) for r in vis),
        result["display"]["confirmed_to_buffer_max_ms"],
        "离屏时延",
    )


def kernel_cost():
    prefix = "comparison/kernel/"
    runs = read(prefix + "result.json")
    check(
        not runs["hardware"]
        and runs["source_sha256"] == source_hash()
        and runs["same_values"] == 11000,
        "原生计时来源",
    )
    for name, n, limit in (("sdf", 8000, 100), ("narrow", 3000, 150)):
        rows = table(prefix + name + ".csv")
        result = runs[name]
        check(
            result["threshold_us"] == limit and len(rows) == result["calls"] == n, "原生阈值与次数"
        )
        ns = []
        for i, r in enumerate(rows):
            check(
                int(r["sample"]) == (i if name == "sdf" else i % 500)
                and int(r["color"]) == (0 if name == "sdf" else [5, 3, 6, 1, 4, 2][i // 500]),
                "原生输入顺序",
            )
            measured = int(r["ticks"]) * 1e9 / runs["hz"]
            same(float(r["ns"]), measured, "原生时钟")
            check(measured >= 0, "原生逆时")
            ns.append(measured)
        for key, fn in (
            ("min_us", min),
            ("median_us", statistics.median),
            ("p99_us", percentile),
            ("max_us", max),
        ):
            same(fn(ns) / 1000, result[key], "直接计时 " + key)
        check(sum(t >= limit * 1000 for t in ns) == result["at_or_above"], "原生超限次数")


def retiming():
    prefix = "comparison/retiming/"
    data = read(prefix + "result.json")
    check(
        data["source_sha256"] == source_hash()
        and not data["hardware"]
        and data["raw_x_mm"] == 2135,
        "余量试验",
    )
    check(set(data["profiles"]) == {"released", "near", "edge"}, "速度组")
    ordered = list(product((1, 2), (20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35)))
    legs = (
        "QR_SCAN RAW_PICK_1 ROUGH_1 STORAGE_1 RAW_PICK_2 ROUGH_2 STORAGE_2 RETURN_TO_START".split()
    )
    for key in ("released", "near", "edge"):
        rows = table(prefix + key + ".csv")
        check(data["pairs"] == len(rows) == len(ordered), "配对圈数")
        values = []
        for r, point in zip(rows, ordered):
            check(
                tuple(int(r[k]) for k in ["zone", "delay_ms", "eff_pct", "drift_mrad_s"]) == point,
                "配对参数",
            )
            same(sum(float(r[k]) for k in legs), float(r["duration_s"]), "八腿行车时间")
            check(
                float(r["gap_mm"]) >= 5.0 - 1.0e-8
                and float(r["ekf_gap_mm"]) > 0
                and float(r["outside_mm"]) >= 8.0
                and float(r["join_mps"]) > 0.01
                and 0 <= float(r["peak_xy_mm"]) <= 3.0
                and 0 <= float(r["peak_yaw_deg"]) <= 0.25
                and r["false_stops"] == r["relaxed"] == "0",
                "余量与放松",
            )
            values.append(float(r["duration_s"]))
        if key == "released":
            base = values
        item = data["profiles"][key]
        check(item["checked_meshes"] > 0 and item["segments"] > 0, "速度诊断覆盖初始与细分网格")
        for k, points in (
            ("duration", values),
            ("time_delta_s", [v - b for v, b in zip(values, base)]),
        ):
            for i, fn in enumerate((min, statistics.median, max)):
                same(fn(points), item[k][i], "配对 " + key + " " + k)
        for k, fn in [
            ("outside_mm", min),
            ("join_mps", min),
            ("peak_xy_mm", max),
            ("peak_yaw_deg", max),
        ]:
            same(fn(float(r[k]) for r in rows), item[k], key + " " + k)
        for i, k in enumerate(("gap_mm", "ekf_gap_mm")):
            same(min(float(r[k]) for r in rows), item["min_gap"][i], key + " " + k)


def patch31(result, linux):
    """Keep deployment, optical and migration gates and restrict the V3.1 runtime deltas."""
    import struct

    parent = ROOT / "integration/RK3588-V3.1/SHA256SUMS"
    check(
        hashlib.sha256(parent.read_bytes()).hexdigest()
        == "e392a2cdd74446f82dd6d9326454b0ff0c831341efa1f5d8b25dd259ecd228ca",
        "V3.1 清单",
    )
    frozen = {r[66:]: r[:64] for r in parent.read_text("utf8").splitlines()}
    permitted = {
        "r1_base": "link local_api node protocol",
        "r1_mission": (
            "actuators backlash calibration camera_ops_extrinsic commission drive drop_calibration "
            "field_sdf match polar_pick race_preflight recorder route service_gate settings "
            "spline stations supervisor toppra"
        ),
        "r1_vision": "calibration camera frustum kalman_2d qr ring_detect stacked_tops",
        "r1_ui": "kiosk_screen web_server",
    }
    prefix = "03ros2_ws/src/"
    edited = {
        f"{pkg}/{pkg}/{name}.py" for pkg, names in permitted.items() for name in names.split()
    }
    edited.update(
        f"r1_mission/r1_mission/{k}.c" for k in ("elastic", "field_kernel", "jerk", "reach")
    )
    edited.add("r1_vision/r1_vision/top_motion_kernel.c")
    edited.update(f"r1_ui/r1_ui/static/{k}" for k in ("app.js", "app.css", "index.html"))
    edited.update(f"{pkg}/setup.py" for pkg in permitted)
    edited.update(f"{pkg}/package.xml" for pkg in (*permitted, "r1_interfaces"))
    edited.update(("r1_interfaces/msg/DiagSnapshot.msg", "r1_interfaces/srv/UploadTrajectory.srv"))
    expected = {prefix + name for name in edited}
    scope = (prefix, "systemd/")
    previous = {k: d for k, d in frozen.items() if k.startswith(scope)}
    current = {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for base in scope
        for p in (ROOT / base).rglob("*")
        if p.is_file() and not any(k == "__pycache__" or k.endswith(".egg-info") for k in p.parts)
    }
    check(
        previous.keys() <= current.keys()
        and {key for key, d in current.items() if d != previous.get(key)} == expected,
        "运行文件增删或差异超出清单",
    )
    check(json.loads((ROOT / "r1_proto_v2.json").read_bytes())["schema"] == 514, "R1 schema")
    motion = result["patch_motion"]
    old = motion["legacy"]
    check(
        old["preserved"] == 3
        and [old["z"], old["x"], old["mount"]] == [150, 79.02, 2.5]
        and old["scale"] == [1.018, 1.005]
        and bytes.fromhex(old["frame"])
        == struct.pack("<BBH3f12x", 6, 0, 0, 1.018, 1.005, math.radians(-2.5))
        and old["post_ack"] == [[False, 1000000], [True, 2000000]],
        "旧标定、安装角或严格回读",
    )
    check(all(motion["optical"].values()) and len(motion["optical"]) == 3, "颜色与内参告警")
    mv = motion["motion"]
    check(
        mv["handoff"] == {"0": [2], "1": [2], "49": [2], "50": [1, 1, 1], "51": [1, 1, 1]}
        and mv["top_cmm"] == [n - bool(n % 10) for n in range(14990, 15001)]
        and mv["parallel_mode"]
        and mv["ack_delta_ms"] > 200
        and mv["rejected_abort"] == 93,
        "动作互锁",
    )
    check(
        motion["button"]
        == [
            [patched, ms, "PD1_LONG" if ms >= 2000 else "PD1_SHORT"]
            for patched in (False, True)
            for ms in (65, 1999, 2000, 2001, 4100)
        ],
        "PD1 长短按",
    )
    peer = motion["peer_limits"]
    check(
        peer["axis_readback"]
        and peer["elevated_gate"] == 145
        and peer["overshoot_rejected"]
        and peer["cases"]
        == [[v, n, n - bool(n % 10)] for v in (0, 1) for n in range(14990, 15001)],
        "控制器编码器上限",
    )
    noisy = motion["splits"]
    check(
        noisy["non_target_splits"] == noisy["throttled_warnings"] == noisy["confirmed_grips"] == 1
        and noisy["target_splits"] == 2
        and noisy["clean_frames"] > 0,
        "转盘裂块",
    )
    pair = result["partial_rings"]
    check(
        pair["recovered"] == pair["reversed_order"] == 3
        and pair["calibration_refusals"] == [1, 2, 3]
        and pair["max_error_px"] < 0.015
        and pair["ambiguous_frames"] == 30
        and pair["both_clipped_rejected"]
        and pair["anchor_offsets"]
        == {"-0.37": True, "-0.38": False, "-0.5": False, "0.44": True, "0.46": False},
        "遮挡与锚点",
    )
    cues = pair["partial_pair"]
    check(
        len(cues) == 9
        and all(
            (r["x"] < 960) == (r["missing"] == 1) == (r["guide"][0] > 0)
            and (r["x"] > 960) == (r["missing"] == 3) == (r["guide"][0] < 0)
            for r in cues
        )
        and {r["missing"] for r in cues if r["rim_overhang_mm"] > 21} == {1, 3},
        "出界引导",
    )
    io, services = result["patch_io"], result["patch_services"]
    check(
        io["mjpeg"] == {"offline": [503] * 4, "online": [200] * 4}
        and io["viewers"] == {"simultaneous": 4, "remaining": 0, "holds": 0},
        "预览握手",
    )
    upgrade = services["upgrade"]
    check(
        upgrade["legacy"] == 12
        and upgrade["plan"] == 16
        and upgrade["early_rollback"]
        and upgrade["dropin_restored"]
        and upgrade["unrelated_unchanged"],
        "旧服务回滚",
    )
    b = services["bridge"]
    check(
        b["accepted"] == 6
        and b["late_callback_safe"]
        and b["disconnect_recovered"]
        and b["cancelled_result"]
        and b["failed_result"]
        and b["duplicate_rejected"]
        and b["kiosk_409"]
        and b["timeout_s"] == 18,
        "重复发车与中文 409",
    )
    check(linux == read("humble/patch31_linux.json"), "安装树 V3.1 记录")
    for rec, svc in ((io, services), (linux, linux)):
        f, u = rec["frames"], rec["usb"]
        check(
            f["waiters"] == 6
            and f["late_wait"]
            and f["deferred_reader"]
            and f["deferred_writer"]
            and 0 <= f["max_wakeup_ms"] < 500
            and 0 <= f["close_ms"] < 500,
            "唤醒与延迟释放",
        )
        check(
            u["opens"] == u["closes"] == 6
            and u["remapped"] == 2
            and u["removed_recovered"]
            and u["querycap"] == 3
            and u["same_node_errors"] == ["ENODEV", "EIO"],
            "重枚举",
        )
        check(
            svc["xrandr"] == ["1024x0", "1280x0"]
            and all(svc["ports"].values())
            and svc["zero_monitors"] == [2.0, 2.0]
            and [v["accepted"] for v in svc["health"]]
            == [True, True, False, True, False, False, False],
            "屏幕及服务",
        )
    check(
        linux["frames"]["primitive"] == "OFD+futex"
        and [r["signal"] for r in linux["signals"]] == ["SIGINT", "SIGTERM"]
        and all(r["native"] and r["elapsed_s"] >= 1.95 for r in linux["signals"]),
        "Linux 等待与退出",
    )


LEGS32 = "QR_SCAN RAW_PICK_1 ROUGH_1 STORAGE_1 RAW_PICK_2 ROUGH_2 STORAGE_2 RETURN_TO_START".split()
FACTORS32 = set(
    product((20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50))
)


def values32(rows, key):
    numbers = [float(r[key]) for r in rows]
    check(all(map(math.isfinite, numbers)) and numbers, "有限测量 " + key)
    return numbers


def pattern32(row):
    return tuple(float(row[k]) for k in ("lag_ms", "eff_pct", "drift_mrad_s", "mount_deg"))


def percent32(result):
    tests = result["motion32"]["percent"]
    rows = table("motion32/percent.csv")
    group = set(product(range(50, 101), (1, 2), ("fly", "stop")))

    def token(q):
        return int(q["scale_pct"]), int(q["zone"]), q["mode"]

    check(
        len(rows) == tests["cases"] == 408
        and {(token(r), int(r["lag_ms"])) for r in rows} == set(product(group, (20, 65))),
        "速度档覆盖",
    )
    check(
        all(
            0 < float(q["chosen_s"]) <= float(q["ordinary_s"]) + 1.0e-6
            and float(q["measured_s"]) > 0
            and float(q["second_s"]) > 0
            and float(q["gap_mm"]) >= 5.0 - 1.0e-8
            and float(q["outside_mm"]) >= 8.0
            and float(q["join_mps"]) > 0.0
            and int(q["segments"]) in (11, 13)
            and 0 <= int(q["relaxed"]) <= int(q["cbf_ticks"])
            for q in rows
        ),
        "速度档双通道",
    )
    check(
        sum(int(q["segments"]) == 11 for q in rows) == tests["projected"] > 0
        and 0 <= tests["seam_error"] < 1.0e-8,
        "航向重分段",
    )
    for q in rows:
        if int(q["scale_pct"]) == 100:
            same(float(q["ordinary_s"]) - float(q["chosen_s"]), tests["gain_s"], "航向收益")
    check(tests["gain_s"] > 0.0, "重分段节省时间")
    for key, fn in (("gap_mm", min), ("outside_mm", min), ("max_xy_mm", max), ("max_yaw_deg", max)):
        same(fn(values32(rows, key)), tests[key], "速度档极值 " + key)
    same(sum(values32(rows, "cbf_ticks")), tests["cbf"], "速度档干预")
    arrivals = table("motion32/launch_percent.csv.gz")
    check(
        len(arrivals) == tests["launches"] == 44064
        and {(token(r), pattern32(r)) for r in arrivals} == set(product(group, FACTORS32)),
        "起步档位与扰动组合",
    )
    check(
        all(
            float(r["gap_mm"]) >= 5.0 - 1.0e-8
            and float(r["outside_mm"]) >= 8.0
            and float(r["join_mps"]) > 0.0
            and 0 < float(r["seconds"]) < 25.0
            and 0 <= float(r["xy_mm"]) <= 2.5
            and 0 <= float(r["yaw_deg"]) <= 0.25
            and 0 <= int(r["relaxed"]) <= int(r["cbf"])
            for r in arrivals
        ),
        "各档出库回放",
    )
    for key, fn in (("gap_mm", min), ("outside_mm", min), ("cbf", sum), ("relaxed", sum)):
        same(fn(values32(arrivals, key)), tests["launch_" + key], "出库复核 " + key)


def scan_floor32(motion):
    """Recompute each speed from the floor integrator, independent of the retimer."""
    from itertools import groupby, zip_longest

    checks = table("motion32/exposure.csv")
    circuits = table("motion32/fly.csv")
    check(len(checks) == len(circuits) == 432, "扫码工况数")
    spec = {1: (1410.0, 330.0, -1.0), 2: (950.0, 340.0, 1.0)}
    traces = {}
    for z in spec:
        nominal = table(f"motion32/trace-fly-{z}.csv")
        traces[z] = {
            int(p["ms"]): tuple(float(p[k]) for k in ("x_mm", "y_mm", "yaw_rad"))
            for p in nominal
            if int(p["leg"]) == 0
        }
    with gzip.open(
        EVIDENCE / "motion32/scan-floor.csv.gz", "rt", newline="", encoding="utf8"
    ) as fp:
        blocks = groupby(csv.DictReader(fp), key=lambda u: int(u["trial"]))
        for j, (case, block) in enumerate(zip_longest(checks, blocks)):
            check(
                case is not None and block is not None and int(case["trial"]) == j == block[0],
                "扫码序号",
            )
            z = int(case["zone"])
            check(
                z == int(circuits[j]["zone"]) and pattern32(case) == pattern32(circuits[j]),
                "扫码工况关联",
            )
            anchor, lateral, sign = spec[z]
            check(
                tuple(float(case[k]) for k in ("x_mm", "y_mm", "ux", "uy", "speed_limit_mps"))
                == (anchor, lateral, sign, 0.0, 0.284),
                "扫码走廊",
            )
            samples = [
                tuple(float(r[k]) for k in ("ms", "x_mm", "y_mm", "yaw_rad")) for r in block[1]
            ]
            check(
                201 <= len(samples) <= 243 and len(samples) - 1 == int(case["intervals"]),
                "扫码点数",
            )
            check(all(math.isfinite(v) for p in samples for v in p), "扫码有限值")
            check(
                0 < samples[0][0] < samples[-1][0] < float(circuits[j]["QR_FLYBY"]) * 1000,
                "扫码首腿时间",
            )
            pos = [sign * (r[1] - anchor) for r in samples]
            check(pos[0] < 0 <= pos[1] and pos[-2] < 300 <= pos[-1], "过线窗口")
            speeds = []
            for a, b in zip(samples, samples[1:]):
                check(
                    a[0] % 5 == 0 and b[0] - a[0] == 5 and sign * (b[1] - a[1]) > 0, "连续正向 5ms"
                )
                speeds.append(math.dist(a[1:3], b[1:3]) / 5)
            if pattern32(case) == (40, 94, 0, 2.46):
                for ms, x, y, yaw in samples:
                    if ms % 10 == 0:
                        u, v, w = traces[z][int(ms)]
                        check(
                            math.dist((x, y), (u, v)) < 0.0003 and abs(w - yaw) < 1e-6,
                            "5ms/10ms 位姿对齐",
                        )
            begin = samples[0][0] - 5 * pos[0] / (pos[1] - pos[0])
            end = samples[-1][0] - 5 * (pos[-1] - 300) / (pos[-1] - pos[-2])
            check(
                0.25 <= min(speeds) <= max(speeds) <= 0.30 and 1000 <= end - begin <= 1200,
                "实际曝光速度与时长",
            )
            for key, value in dict(
                start_ms=begin,
                end_ms=end,
                duration_s=(end - begin) / 1000,
                v_min_mps=min(speeds),
                v_max_mps=max(speeds),
                yaw_deg=math.degrees(max(abs(a[3]) for a in samples)),
                lateral_mm=max(abs(a[2] - lateral) for a in samples),
            ).items():
                same(float(case[key]), value, "扫码记录 " + key)
    for z in spec:
        subset = [r for r in checks if int(r["zone"]) == z]
        result = motion["benchmark"][f"fly{z}"]["exposure"]
        check(len(subset) == result["cases"] == 216 and result["floor_ms"] == 5, "扫码统计")
        for tag, key, op in (
            ("intervals", "intervals", sum),
            ("v_min_mps", "v_min_mps", min),
            ("v_max_mps", "v_max_mps", max),
            ("duration_min_s", "duration_s", min),
            ("duration_max_s", "duration_s", max),
            ("max_lateral_mm", "lateral_mm", max),
            ("max_yaw_deg", "yaw_deg", max),
        ):
            same(result[tag], op(values32(subset, key)), "扫码统计 " + tag)


def motion32(result):
    from collections import defaultdict

    motion = result["motion32"]
    scan_floor32(motion)
    approach = motion["approach"]
    check(
        approach["errors"] == approach["refused"] == 12
        and 0 <= approach["worst"] < 1e-8
        and len(approach["gain_s"]) == 2
        and min(approach["gain_s"]) > 0.005,
        "扫码进场 C2 重分配",
    )
    check(
        motion["gradients"]["control_partials"] == 432
        and motion["gradients"]["max_normalized_error"] < 1.0e-5
        and motion["jets"]["wheel_derivatives"] == 22176
        and motion["jets"]["max_error"] < 1.0e-6,
        "解析导数",
    )
    j = motion["joins"]
    check(
        j["accepted"] == 546
        and j["refused"] == 1092
        and j["tapers"] == 21
        and 0 <= j["worst"] < 1.0e-8,
        "C2 接缝批量检查",
    )
    a = motion["taper"]
    check(
        a["cases"] == 96
        and a["wire_joins"] == 256
        and a["corner_cases"] == 256
        and a["interior"] > 15
        and all(
            0 <= a[k] < 1.0e-8
            for k in ("max_jet_error", "max_shift_mm", "support_error_mm", "limit_error_mps")
        ),
        "终端三次修正与角点约束",
    )
    for mode in ("fly", "stop"):
        both = table("motion32/" + mode + ".csv")
        check(len(both) == 432, "默认场地回放")
        legs = LEGS32 if mode == "stop" else ["QR_FLYBY", *LEGS32[2:]]
        for zone in (1, 2):
            rows = [r for r in both if int(r["zone"]) == zone]
            s = motion["benchmark"][mode + str(zone)]
            check(
                len(rows) == s["cases"] == 216 and {pattern32(r) for r in rows} == FACTORS32,
                "默认工况集合",
            )
            for r in rows:
                check(
                    r["mode"] == mode
                    and float(r["min_join_mps"]) > 0.0
                    and float(r["min_gap_mm"]) >= 5.0 - 1.0e-8
                    and float(r["outside_zone_mm"]) >= 8.0
                    and r["cbf_ticks"] == r["relaxed_ticks"] == "0",
                    "默认连续净空与滚接",
                )
                seconds = [float(r[k]) for k in legs]
                check(min(seconds) > 0.0, "行驶分段")
                same(sum(seconds), float(r["seconds"]), "分腿总时", 1.0e-5)
                if pattern32(r) == (40, 94, 0, 2.46):
                    for key in r:
                        if key != "mode":
                            same(float(r[key]), s["reference"][key], "标称数据 " + key)
            same(min(values32(rows, "min_gap_mm")), s["min_gap_mm"], "默认净空")
            same(min(values32(rows, "outside_zone_mm")), s["min_outside_mm"], "区外净空")
            same(max(values32(rows, "seconds")), s["peak_s"], "最慢跑图")
            same(statistics.median(values32(rows, "seconds")), s["median_s"], "中位跑图")
            check(s["collisions"] == s["stops_in_rough"] == s["cbf_ticks"] == 0, "默认安全汇总")
    for group, file in (("motion32", "obstacles"), ("extra32", "stress")):
        extra = group == "extra32"
        stats = result[group] if extra else motion["layouts"]
        scenarios = read(group + "/layouts.json")
        rows = table(group + "/" + file + ".csv")
        traces = defaultdict(list)
        for r in rows:
            traces[int(r["seed"]), int(r["index"]), int(r["zone"])].append(r)
        check(len(traces) == stats["feasible"] + 2 * extra, "可通行样本")
        key = "min_gap_mm" if extra else "gap_mm"
        for col, k, limit in (
            (key, "min_gap_mm", 5.0 - 1.0e-8),
            ("outside_zone_mm", "outside_zone_mm", 8.0),
        ):
            same(min(values32(rows, col)), stats[k], "障碍净空")
            check(stats[k] >= limit, "障碍物安全下界")
        check(
            min(values32(rows, "min_join_mps")) > 0.0
            and max(values32(rows, "max_segments")) <= 24
            and min(values32(rows, "seconds")) > 0.0
            and stats["collisions"] == stats["stops_in_rough"] == 0,
            "障碍物连续行驶",
        )
        for field in ("cbf_ticks", "relaxed_ticks"):
            check(
                min(values32(rows, field)) >= 0 and sum(values32(rows, field)) == stats[field],
                field,
            )
        times = []
        excluded = {(321296, 124), (321296, 203)} if extra else {(514032, 59)}
        blocked = stats["independent_blocked" if extra else "blocked"]
        check({(s["seed"], s["index"]) for s in blocked} == excluded, "封闭布局")
        check(
            len(scenarios)
            == len({(s["seed"], s["index"]) for s in scenarios})
            == len(traces) + len(excluded),
            "场景总量",
        )
        for c in scenarios:
            route = traces.pop((c["seed"], c["index"], c["zone"]), None)
            obs = (c if extra else c["layout"])["obstacles"]
            check(
                1 <= len(obs) <= 3 and all(o["shape"] in ("rect", "circle") for o in obs),
                "障碍物类型",
            )
            if not c.get("recheck") and (extra or route):
                times.append(c["preview_ms" if extra else "plan_ms"])
            check((route is None) == ((c["seed"], c["index"]) in excluded), "无解安全拒绝")
            if not route:
                continue
            if extra:
                corners = {
                    (65, 93, 35, 0.0),
                    (65, 93, -35, 2.5),
                    (20, 95, 35, 2.46),
                    (20, 96, -35, 2.46),
                }
                expected = {("stop", *j) for j in (FACTORS32 if c["expanded"] else corners)}
                if c["flyby"]:
                    expected.update(("fly_window", *j) for j in corners)
                check(
                    len(route) == len(expected)
                    and {(r["mode"], *pattern32(r)) for r in route} == expected,
                    "扩展工况",
                )
                check(all(round(c["preview_ms"], 5) == float(r["ms"]) for r in route), "预览原始值")
            else:
                check(
                    len(route) == 3
                    and {
                        (int(r["lag_ms"]), int(r["eff_pct"]), int(r["drift_mrad_s"])) for r in route
                    }
                    == {(20, 93, 35), (65, 93, -35), (65, 93, 35)}
                    and all(
                        int(r["objects"]) == len(obs)
                        and float(r["plan_ms"]) == round(c["plan_ms"], 4)
                        for r in route
                    ),
                    "随机布局原始值",
                )
        check(not traces and len(times) == (780 if extra else 119), "布局覆盖度")
        prefix = "preview" if extra else "plan"
        all_times = [c[prefix + "_ms"] for c in scenarios]
        check(min(all_times) > 0 and all(map(math.isfinite, all_times)), "布局计时有效")
        same(max(all_times), stats[prefix + "_all_max_ms"], "含复验与拒绝的最大耗时")
        if extra:
            check(
                not read("extra32/faults.json") and read("extra32/blocked.json") == blocked,
                "扩展无漏项",
            )
            check(
                sum(r["mode"] == "stop" for r in rows) == stats["circuits"]
                and sum(r["mode"] == "fly_window" for r in rows) == stats["fly_windows"],
                "飞越窗口",
            )
        else:
            check(
                len(rows) == stats["drives"] == 357 and len(times[:60]) == stats["first_set"] == 60,
                "首批布局",
            )
            same(max(times[:60]), stats["first_max_ms"], "首批规划峰值")
        for kind, func in [
            ("median", statistics.median),
            ("p95", lambda v: percentile(v, 95)),
            ("max", max),
        ]:
            same(func(times), stats[("preview_" if extra else "plan_") + kind + "_ms"], "规划耗时")
        check(sum(v < 200 for v in times) == stats["lt200ms"], "200 ms 实测")
    study = result["budget32"]
    bend = study["outer_bend"]
    left, center, right = bend["measured_wire_sd_mm"]
    diagonal = 612.0 / math.sqrt(2.0)
    delta = 148.0 + 108.0 / math.sqrt(2.0)
    radius = (diagonal**2 + delta**2) / (2 * delta)
    check(
        bend["disc_mm"] == 148.0
        and bend["lateral_mps2"] == 0.65
        and bend["min_control_step_mm"] > 0
        and -diagonal <= left[0] < 0 < right[0] <= diagonal
        and abs(center[0]) < 1.0e-5
        and center[1] >= 148.0
        and max(left[1], right[1]) <= 148.0 - delta,
        "暂存侧几何约束",
    )
    for k, target in (
        ("half_span_mm", diagonal),
        ("drop_mm", delta),
        ("min_radius_upper_mm", radius),
        ("peak_curvature_speed_upper_mps", math.sqrt(0.00065 * radius)),
        ("target_radius_mm", 360.0 / 0.65),
    ):
        same(bend[k], target, "暂存侧转弯上限")
    rotations = table("budget32/rotations.csv")
    check(sum(values32(rotations, "count")) == 24, "载物 R 次数")
    for key in ("base", "shaped"):
        duration = sum(int(r["count"]) * float(r[key + "_s"]) for r in rotations)
        same(duration, study["loaded_r_" + key + "_s"], "R 运动时间")
    segments = table("budget32/segments.csv")
    check(
        len(study["cases"]) == 8 and {r["case"] for r in segments} == set(study["cases"]),
        "时间分配对照",
    )
    for name, c in study["cases"].items():
        parts = [r for r in segments if r["case"] == name]
        check(set(c["legs"]) == {r["leg"] for r in parts}, "时间分配腿数")
        for k in ("ideal", "jerk", "prepared"):
            same(sum(values32(parts, k)), c[k], "固定几何 " + k, 1e-5)


def image_votes(probe, scan):
    """Validate SOE ordering, retry isolation and the two-frame latch."""
    pixels = table("fly32/exposures.csv")
    check(
        len(pixels) == probe["images"] and sum(int(q["clear"]) for q in pixels) == probe["visible"],
        "扫码图像计数",
    )
    cursor = 0
    for case, r in enumerate(scan):
        n = int(r["clear"]) + int(r["obscured"])
        rows = pixels[cursor : cursor + n]
        cursor += n
        t = [int(q["exposure_ns"]) for q in rows]
        seen = [int(q["clear"]) for q in rows]
        retry = [int(q["retry"]) for q in rows]
        closed = [int(q["closed"]) for q in rows]
        lock = [int(q["latch"]) for q in rows]
        check(
            n == len(rows) >= 2
            and set(seen + retry + lock + closed) <= {0, 1}
            and all(
                (int(q["case"]), int(q["seq"])) == (case, j)
                and all(math.isfinite(float(q[k])) for k in ("x_mm", "y_mm", "yaw_rad"))
                for j, q in enumerate(rows, 1)
            )
            and all(
                0 < x < y or (0 < x == y and closed[j]) for j, (x, y) in enumerate(zip(t, t[1:]), 1)
            )
            and sum(closed) == retry[-1]
            and (not retry[-1] or closed[retry.index(1) - 1])
            and not any(l and c for l, c in zip(lock, closed))
            and retry == sorted(retry)
            and retry[0] == 0
            and retry[-1] == int(r["mode"] != "early")
            and sum(seen) == int(r["clear"]),
            "飞越帧次序",
        )
        if r["mode"] == "opaque":
            check(sum(lock) == sum(seen) == int(r["latched_ns"]) == 0, "遮挡不得锁码")
        else:
            check(
                sum(lock) == lock[-1] == 1
                and int(r["latched_ns"]) == t[-1]
                and seen[-2:] == [1, 1]
                and retry[-1] == retry[-2]
                and t[-1] - t[-2] <= 300000000,
                "两张新曝光锁码",
            )
            if r["mode"] == "late":
                check(
                    seen[0]
                    and 0 in seen[1 : retry.index(1)]
                    and t[-1] - t[retry.index(1)] >= 300000000,
                    "反光恢复需重拍",
                )
    check(cursor == len(pixels), "扫码残留记录")
    for zone, label in product((1, 2), ("glare", "opaque", "clear", "recovered")):
        data = (EVIDENCE / "fly32" / f"z{zone}-{label}.jpg").read_bytes()
        check(
            data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9") and len(data) > 1000,
            "扫码样图",
        )


def rescan32(result):
    from importlib import import_module

    # Compare complete three-mount wire hashes, not just eligibility totals.
    index = {
        (q["seed"], q["index"], q["zone"]): q["wire_sha256"] for q in read("grid32/coverage.json")
    }
    for q in read("comparison/rates/maps.json"):
        if "100" in q["wire"]:
            key = q["seed"], q["index"], q["zone"]
            check(key not in index, "复扫地图重复")
            index[key] = q["wire"]["100"]
    check(len(index) == 1140, "复扫地图覆盖")
    sys.path.insert(0, str(ROOT / "tests"))
    try:
        actual = import_module("rescan32").review(EVIDENCE / "fly32", compare=index)
    finally:
        sys.path.pop(0)
    check(actual == result["fly32"]["obstacles"], "近障制动与复扫")


def boundary32(info, active):
    """Check the active approach against every phase of the three critical cycles."""
    from collections import defaultdict

    rows = table("safety32/boundary.csv")
    jaws = table("safety32/boundary_jaws.csv")
    commands = table("safety32/boundary_bus.csv")

    def key(x):
        return int(x["cycle_ms"]), int(x["seed"])

    ids = list(product((5400, 5440, 5500), range(36)))
    check([key(q) for q in rows] == ids and len(rows) == info["cases"] == 108, "边界相位覆盖")
    check(len(commands) == info["commands"], "边界命令数")

    def grouped(items):
        result = defaultdict(list)
        for item in items:
            result[key(item)].append(item)
        check(list(result) == ids, "边界分组")
        return result

    grasps = grouped(jaws)
    events = grouped(commands)
    checked = {}
    peak = 0.0
    for row in rows:
        period, seed = case = key(row)
        group = grasps[case]
        stream = events[case]
        stop = bool(int(row["stopped"]))
        retry = int(row["recovered"])
        expected_stop = (period == 5440 and seed in (1, 2, 3, 4, 5, 8, 9)) or (
            period == 5500 and 1 <= seed <= 11
        )
        before = (period == 5400 and 1 <= seed <= 11) or (period == 5440 and seed in (6, 7, 10, 11))
        check(
            stop == expected_stop
            and retry == int(before)
            and int(row["onset"]) == int(stop) + retry,
            "边界保护动作",
        )
        zone = 1 + seed % 2
        check(
            int(row["zone"]) == zone
            and row["wire"] == active[zone]
            and row["fixed"] == "0"
            and float(row["gap_mm"]) >= 5
            and float(row["outside_mm"]) >= 8
            and row["order"] == "156",
            "边界进场轨迹",
        )
        count = 1 if stop else 3
        check(int(row["confirmed"]) == count and len(group) == count + int(stop), "边界夹取总数")
        windows = []
        previous = None
        for i, jaw in enumerate(group):
            t = int(jaw["closing_ms"])
            n = int(jaw["index"])
            age = float(jaw["age_ms"])
            safe = 550 <= age and age + 120 <= period
            check(
                jaw["requested"] == "156"[i]
                and int(jaw["step"]) == i + 1
                and -1e-6 <= age < period
                and safe == (i < count)
                and int(jaw["settled"]) == int(safe)
                and -0.35 <= float(jaw["extension_mm"]) <= 85.35,
                "边界闭爪相位",
            )
            origin = t - n * period - age
            if previous is not None:
                same(previous, origin, "边界分度时钟", 2e-6)
            previous = origin
            u = min(1.0, max(0.0, age / 550))
            angle = math.radians(240 + 120 * (n - 1 + u * u * (3 - 2 * u) - i))
            error = math.hypot(
                float(jaw["x_mm"]) - 2470 - 100 * math.cos(angle),
                float(jaw["y_mm"]) - 1200 - 100 * math.sin(angle),
            )
            check(error < 1.0 and abs(error - float(jaw["error_mm"])) < 2e-6, "边界夹取精度")
            check(
                sum(
                    int(e["ms"]) == t
                    and e["kind"] == "SERVO_CMD"
                    and e["cmd"] == "1"
                    and e["goal"] == "1150"
                    for e in stream
                )
                == 1,
                "边界闭爪命令",
            )
            if safe:
                windows.append(n)
                peak = max(peak, float(jaw["error_mm"]))
        check(len(windows) - len(set(windows)) == int(row["same_window"]), "边界同窗实抓")
        stamps = [int(e["ms"]) for e in stream]
        check(
            stamps == sorted(stamps) and all(e["kind"] in ("ARM_CMD", "SERVO_CMD") for e in stream),
            "边界总线顺序",
        )

        def cancel(e):
            return e["kind"] == "ARM_CMD" and e["cmd"] == "4"

        aborts = [i for i, e in enumerate(stream) if cancel(e) and e["axis"] == "0"]
        check(len(aborts) == int(row["onset"]), "边界撤销次数")
        if stop:
            suffix = [e for e in stream if int(e["ms"]) > int(group[-1]["closing_ms"])]
            check(suffix and all(cancel(e) for e in suffix), "边界未知夹持锁止")
        delay = int(row["first_recovery_ms"])
        if retry:
            k = aborts[0]
            later = next((e for e in stream[k + 1 :] if not cancel(e)), None)
            check(
                later is not None
                and later["kind"] == "ARM_CMD"
                and later["cmd"] == "1"
                and later["axis"] == "0"
                and int(later["z"]) >= 7500
                and int(later["x"]) == int(later["r"]) == 0
                and int(later["ms"]) - stamps[k] == delay
                and delay >= 220
                and windows[1] > windows[0]
                and int(group[0]["closing_ms"])
                < stamps[k]
                < int(later["ms"])
                < int(group[1]["closing_ms"]),
                "边界纯 Z 回撤",
            )
        else:
            check(delay == 0, "边界不实回撤")
        g = checked.setdefault(str(period), dict(latched=0, recovered=0, confirmed=0))
        g["latched"] += int(stop)
        g["recovered"] += retry
        g["confirmed"] += count
    check(checked == info["periods"] and info["peak_mm"] == peak, "边界汇总")
    for k, want in (("latched", 18), ("recovered", 15), ("confirmed", 288)):
        check(sum(v[k] for v in checked.values()) == info[k] == want, "边界记录 " + k)


def restart32(result):
    from itertools import permutations

    info = result["safety32"]["restart"]
    feedback = table("safety32/rest.csv")
    flags = {
        "clean": "accept",
        "shift": "accept",
        "cancel": "interrupt",
        "held": "interrupt",
        "z_range": "interrupt",
        "fault": "fault",
        "wheel": "interrupt",
        "repeat_host": "interrupt",
        "repeat_mcu": "interrupt",
    }
    for k in (
        "duplicate",
        "contact_unknown",
        "grip_angle",
        "arch",
        "moving",
        "sparse",
        "drift",
        "oscillate",
        "slow_host",
        "slow_mcu",
    ):
        flags[k] = "timeout"
    check(
        len(feedback) == info["feedback"] == len(flags)
        and {x["mode"]: x["action"] for x in feedback} == flags,
        "撤销反馈时序",
    )
    for x in feedback:
        if x["action"] == "accept":
            check(int(x["last"]) == 6 + int(x["mode"] == "shift"), "撤销反馈稳定区间")

    rows = table("safety32/shift.csv")
    jaws = table("safety32/shift_jaws.csv")
    late = [(5400, 9), (5440, 1), (5500, 1)]
    cases = [(4300, i) for i in range(216)] + [(6400, i) for i in range(1, 12)] + late
    orders = ["".join(p) for p in permutations("156")]
    check(len(rows) == info["attempted"] == len(cases) and info["ordinary"] == 216, "转盘相位覆盖")
    take = iter(jaws)
    accepted = skipped = retries = candidates = ordinary = extended = 0
    routes = {}
    peak = 0.0
    times = []
    for row, key in zip(rows, cases):
        period, seed = key
        closing = key in late
        zone = int(row["zone"])
        check(int(row["fixed"]) == int(closing), "定时故障与当前轨迹分组")
        if closing:
            check(
                row["wire"] == "277c79391dfdd36dbb38469c20ed7a158e52f7f5f2b742344e2ed021965f3126",
                "历史故障轨迹摘要",
            )
        else:
            check(
                len(bytes.fromhex(row["wire"])) == 32
                and routes.setdefault(zone, row["wire"]) == row["wire"],
                "当前进场轨迹摘要",
            )
        order = orders[seed // 36]
        check(
            (int(row["cycle_ms"]), int(row["seed"])) == key
            and row["order"] == order
            and int(row["zone"]) == 1 + (seed // 36 + seed % 36) % 2
            and int(row["stopped"]) == closing
            and int(row["confirmed"]) == (1 if closing else 3)
            and float(row["gap_mm"]) >= 5
            and float(row["outside_mm"]) >= 8,
            "转盘相位与顺序",
        )
        retry = int(row["recovered"])
        elapsed = int(row["first_recovery_ms"])
        check(
            0 <= retry == int(row["onset"]) - int(closing)
            and (elapsed >= 220 if retry else elapsed == 0),
            "撤销后垂直回撤",
        )
        if retry:
            times.append(elapsed)
        retries += retry
        stations = []
        last = None
        for seq in range(2 if closing else 3):
            jaw = next(take, None)
            check(
                jaw is not None
                and (int(jaw["cycle_ms"]), int(jaw["seed"])) == key
                and int(jaw["step"]) == seq + 1
                and jaw["requested"] == order[seq],
                "夹爪动作顺序",
            )
            n = int(jaw["index"])
            age = float(jaw["age_ms"])
            stamp = int(jaw["closing_ms"])
            known = 550 <= age and age + 120 <= period
            check(
                -1e-6 <= age < period
                and known == int(jaw["settled"])
                and known == (not closing or not seq)
                and -0.35 <= float(jaw["extension_mm"]) <= 85.35,
                "分度窗口与夹爪",
            )
            absolute = period * n + age
            if last:
                check(
                    stamp > last[0] and abs(stamp - last[0] - absolute + last[1]) < 0.00001,
                    "闭爪间隔和相位差",
                )
            last = (stamp, absolute)
            t = min(1.0, max(0.0, age / 550))
            angle = math.radians(
                240 + 120 * (n - 1 + t * t * (3 - 2 * t) - "156".index(order[seq]))
            )
            dist = math.hypot(
                float(jaw["x_mm"]) - 2470 - 100 * math.cos(angle),
                float(jaw["y_mm"]) - 1200 - 100 * math.sin(angle),
            )
            check(dist < 1 and abs(dist - float(jaw["error_mm"])) < 2e-6, "偏置转盘夹点")
            if known:
                stations.append(n)
                accepted += 1
                peak = max(peak, float(jaw["error_mm"]))
            else:
                skipped += 1
        same_count = len(stations) - len(set(stations))
        check(
            same_count == int(row["same_window"]) and (period != 6400 or same_count == 1),
            "同窗实抓次数",
        )
        if period == 4300:
            candidates += int(row["same_hover"])
            ordinary += same_count
        elif period == 6400:
            extended += same_count
    check(
        next(take, None) is None
        and info["confirmed"] == accepted == 684
        and info["latched"] == skipped == 3
        and info["recovered"] == retries > 0
        and info["earliest_ms"] == min(times)
        and info["error_mm"] == peak
        and info["same_6400"] == extended == 11
        and info["same_4300"] == ordinary
        and info["hovers"] == candidates > 0,
        "分度回放汇总",
    )
    boundary32(info["boundary"], routes)


def controls32(result):
    restart32(result)
    tests = result["safety32"]
    tray = table("safety32/tray.csv")
    points = set(
        product(range(2), (75, 85, 100), range(3), range(20), (0, 35, 540, 925, 1250, 1800, 2750))
    )
    check(
        len(tray) == len(points) == tests["tray"]["cases"] == 2520
        and {tuple(int(r[k]) for k in ("loaded", "gate", "slot", "phase", "delay")) for r in tray}
        == points,
        "托盘延迟覆盖",
    )
    for r in tray:
        check(
            int(r["trigger"]) + int(r["delay"])
            == int(r["ready"])
            <= int(r["landing"])
            < int(r["finish"])
            and abs(int(r["z_cmm"]) - 10900) < 36,
            "托盘先确认后下降",
        )
    check(
        tests["tray"]["invalid_descents"] == 0
        and min(int(r["landing"]) - int(r["ready"]) for r in tray) == tests["tray"]["min_slack_ms"],
        "托盘时序",
    )
    veto = table("safety32/veto.csv")
    check(
        len(veto) == tests["veto"]["cases"] == 12
        and {(int(r["seed"]), int(r["offset"])) for r in veto}
        == set(product((1, 2), (64, 102, 155, 190, 224, 296))),
        "起转注入",
    )
    for r in veto:
        stopped = int(r["offset"]) == 296
        check(
            int(r["fe"]) >= 1
            and int(r["halted"]) == stopped
            and int(r["observed"]) == 1 - stopped
            and (int(r["recover_ms"]) >= 220 if not stopped else r["recover_ms"] == "0"),
            "起转撤销和垂直回撤",
        )
    veto = table("safety32/envelope.csv")
    check(
        len(veto) == tests["envelope"]["cases"] == 24
        and {
            (int(r["seed"]), int(r["fly"]), int(r["after"]), (r["field"], int(r["value"])))
            for r in veto
        }
        == set(
            product(range(2), range(2), range(2), (("x_cmm", 501), ("x_cmm", -1), ("z_cmm", 7499)))
        )
        and all(r["starts"] == r["after"] == r["aborts"] for r in veto),
        "行进包络中断",
    )
    wheels = table("safety32/terminal.csv")
    check(
        len(wheels) == tests["terminal"]["cases"] == 4
        and min(values32(wheels, "release_ms")) == tests["terminal"]["earliest_ms"] >= 300
        and sum(values32(wheels, "rollover")) == 2,
        "轮速末帧与回绕",
    )
    probe = result["fly32"]
    scan = table("fly32/flyby.csv")
    image_votes(probe, scan)
    check(len(scan) == probe["cases"] == 40 and probe["stale_decode_rejected"], "飞越总数")
    for mode, key in (("early", "early"), ("late", "recovered"), ("opaque", "opaque")):
        group = [r for r in scan if r["mode"] == mode]
        check(len(group) == probe[key] and {int(r["zone"]) for r in group} == {1, 2}, "扫码分组")
        for r in group:
            check(
                400.0 <= float(r["wake_mm"]) <= 450.0
                and int(r["lead_ms"]) > 700
                and float(r["outside_mm"]) >= 8.0
                and float(r["min_gap_mm"]) >= 5.0 - 1.0e-8
                and (int(r["prep_ticks"]) > 0) == (r["view"] == "valid")
                and float(r["raw_error_mm"]) < 4.0,
                "扫码取景与预摆",
            )
            points = [
                r[p + "_" + axis + "_mm"] for p in ("abort", "stopped") for axis in ("x", "y")
            ]
            if mode == "early":
                check(
                    not any(points)
                    and float(r["brake_displacement_mm"]) == float(r["initial_error_mm"]) == 0.0,
                    "飞越无制动",
                )
            else:
                ax, ay, sx, sy = map(float, points)
                qx, qy = float(r["qr_x_mm"]), float(r["qr_y_mm"])
                check(
                    math.dist((ax, ay), (sx, sy)) > 0.0
                    and math.isclose(
                        math.dist((ax, ay), (sx, sy)),
                        float(r["brake_displacement_mm"]),
                        abs_tol=1e-8,
                    )
                    and math.isclose(
                        math.dist((qx, qy), (sx, sy)), float(r["initial_error_mm"]), abs_tol=1e-8
                    ),
                    "制动净位移与停位偏差复算",
                )
            check(
                int(r["starts"]) == 1 + int(mode == "late")
                and int(r["continued"]) == (mode != "opaque")
                and int(r["nudges"]) == (float(r["initial_error_mm"]) > 55.0)
                and float(r["after_nudge_mm"]) <= 55.0
                and (
                    int(r["stop_ms"]) == int(r["retry"]) == 0
                    if mode == "early"
                    else 100 <= int(r["stop_ms"]) <= 240 and int(r["retry"]) > 0
                ),
                "扫码刹停与恢复",
            )
    check(probe["adjusted"] == sum(values32(scan, "nudges")) == 2, "扫码对正次数")
    for key, col in (
        ("stop_ms", "stop_ms"),
        ("stop_mm", "initial_error_mm"),
        ("brake_displacement_mm", "brake_displacement_mm"),
        ("wake_mm", "wake_mm"),
    ):
        samples = [x for x in values32(scan, col) if x]
        check(probe[key] == [min(samples), max(samples)], "扫码极值 " + col)
    table_data = result["table32"]
    sys.path.insert(0, str(ROOT / "tests"))
    try:
        import cadence32

        probe = cadence32.review(EVIDENCE / "table32/cadence.csv")
        check(table_data["noise"] == dict(changes=cadence32.CHANGES, **probe), "停顿节拍与噪声")
    finally:
        sys.path.pop(0)
    check(table_data["arrival"] == {"accepted": 240, "denied": 2880}, "到站观测三色刚体一致性")
    same_window = table_data["same_window"]
    check(
        same_window["wide_before_second"] == same_window["trimmed"] == 1
        and same_window["confirmed"] == 2
        and same_window["events"].count("same_hover") == 1
        and table_data["single"]["jitter_denied"]
        and all(
            abs(v["dwell_s"] - 1.8) < 0.03 and 0 < v["late_s"] < 0.32 for v in table_data["cadence"]
        ),
        "转盘停顿窗与原位修正",
    )
    doc = result["recorder32"]
    check(
        [doc[k] for k in ("total_runs", "retained", "stages")] == [37, 30, 8]
        and doc["api"]
        and doc["jpeg_bytes"] > 0
        and doc["preserved_foreign"]
        and not doc["queue_blocked"]
        and doc["totals"]["overlap_s"] == 3,
        "异步复盘",
    )


def optical32(result):
    stats = result["precision32"]
    paper = stats["paper"]
    check(
        paper["occluded_not_measured"]
        and paper["shift_checked"]
        and [r["used"] for r in paper["cases"]] == [2, 3, 2, None, None, None]
        and all(r["outlier"] not in r["tested"] for r in paper["cases"]),
        "同组先验与回观坐标",
    )
    tests = table("precision32/black_arc.csv")
    glare = stats["glare"]
    check(
        len(tests) == glare["cases"] == 288
        and {tuple(float(r[k]) for k in ("width_deg", "offset_px", "seed")) for r in tests}
        == set(product((50.0, 72.0, 92.0), (0.3, 1.0, 2.0, 3.0), range(24))),
        "高光图像",
    )
    for before, col in (("before_px", "v31_px"), ("after_px", "v32_px")):
        values = values32(tests, col)
        same(statistics.mean(values), glare[before]["mean"], "高光均值")
        same(max(values), glare[before]["maximum"], "高光峰值")
        same(percentile(values, 95), glare[before]["p95"], "高光分位")
    check(
        sum(float(r["v32_px"]) < float(r["v31_px"]) for r in tests) == glare["improved"], "高光改进"
    )
    raw = table("precision32/fusion.csv")
    q = stats["fusion"]
    check(
        len(raw) == q["trials"] == 1024
        and all(
            int(r["sample"]) == i
            and int(r["frame"]) == i % 4
            and int(r["circle"]) == (i // 4) % 3
            and float(r["injected_px"]) == 3.0
            for i, r in enumerate(raw)
        ),
        "四帧注入",
    )
    for col, name in (("single_mse", "single_rms_px"), ("clean_fused_mse", "fused_rms_px")):
        same(math.sqrt(statistics.mean(values32(raw, col))), q[name], "四帧均方根")
    same(max(values32(raw, "outlier_max_px")), q["worst_px"], "离群误差")
    same(q["single_rms_px"] / q["fused_rms_px"], q["gain"], "融合增益")
    b = result["bench32"]
    drop = b["first_release"]
    check(
        drop["rejected"] == ["high", "low", "both", "hidden_cap"]
        and abs(drop["length_mm"] - 180.0) < 0.15
        and abs(drop["theta_deg"]) < 0.04
        and 1.0 <= drop["h_eff_mm"] <= 60.0
        and 0 <= drop["base"]["spread_mm"] < 0.12
        and 0 <= drop["base"]["centroid_gap_mm"] < 0.3
        and all(
            len(drop["base"][k]) == 2 and all(math.isfinite(v) for v in drop["base"][k])
            for k in ("high_px", "low_px", "floor_px")
        ),
        "首次实放双高度底边测量",
    )
    x = b["backlash"]
    check(
        x["config"] == dict(pairs=3, rollback_verified=True, rejections=4, diag_bytes=68)
        and x["r_backlash_cdeg"] == 100 * x["r_backlash_deg"] == 23
        and x["x_backlash_cmm"] == 100 * x["x_backlash_mm"] == 40
        and x["unidirectional_approach"],
        "间隙回读",
    )
    check(
        {d["ring"] for d in b["releases"]} == {1, 2, 3}
        and all(
            d["ring"] == d["measured"]["ring"] and d["after_mm"] < d["before_mm"]
            for d in b["releases"]
        ),
        "回拍修正",
    )


def grid_rows():
    names = "seed index zone mode lag_ms eff_pct drift_mrad_s mount_deg seconds gap_mm outside_mm join_mps cbf relaxed xy_mm yaw_deg".split()
    with gzip.open(EVIDENCE / "grid32/circuits.csv.gz", "rt", encoding="ascii", newline="") as fp:
        rows = csv.reader(fp)
        check(next(rows, None) == names, "全工况表头")
        yield from rows


def grid32(result):
    from collections import Counter

    g = result["grid32"]
    sys.path.insert(0, str(ROOT / "tests"))
    try:
        import rate_cases
        import aisle32
        import berth32

        check(berth32.review(EVIDENCE / "grid32") == g["berth"], "启停区两侧绕行与超时复查")
        check(aisle32.review(EVIDENCE / "grid32") == g["aisle"], "通道非对称与同宽窄门复查")

        check(rate_cases.review(EVIDENCE / "grid32") == g["regression"], "扩展速度工况复查")
    finally:
        sys.path.pop(0)
    sample = read("grid32/coverage.json")
    check(
        read("grid32/failures.json") == [] and g["collisions"] == g["failures"] == 0,
        "交叉回放失败记录",
    )
    schedules = {}
    for path in ("motion32", "extra32"):
        for rec in read(path + "/layouts.json"):
            k = rec["seed"], rec["index"], rec["zone"]
            sig = rec.get("wire_sha256", {})
            check(
                (k in schedules) == rec.get("recheck", False) and schedules.get(k, sig) == sig,
                "重复布局线帧一致性",
            )
            schedules[k] = sig
            if "flyby" in rec:
                check(rec["flyby"] == ("fly" in sig), "飞越帧覆盖")
    sets = ((358832, 60), (514032, 60), (20261229, 360), (321296, 360), (6202419, 60))
    keys = [(s, i, 1 + i % 2) for s, n in sets for i in range(n)]
    check(set(keys) == set(schedules) and len(sample) == g["layouts"] == 900, "交叉布局范围")
    closed = [[514032, 59], [321296, 124], [321296, 203]]
    check(g["blocked"] == closed, "封闭分离证据")
    corners = sorted(FACTORS32)
    check(len(corners) == g["conditions"] == 216, "底盘工况覆盖")
    rows = grid_rows()
    count = Counter()
    lo = [math.inf] * 8
    hi = [0.0] * 8
    ticks = relaxed = n = 0
    for k, item in zip(keys, sample):
        sig = schedules[k]
        check(
            tuple(item[q] for q in ("seed", "index", "zone")) == k
            and item["wire_sha256"] == sig
            and item["errors"] == 0
            and item["count"] == 216 * len(sig),
            "全工况线帧绑定",
        )
        if list(k[:2]) in closed:
            check(not sig, "封闭布局漏拒绝")
            continue
        check(
            set(sig) in ({"stop"}, {"fly", "stop"})
            and all(len(v) == 64 and all(c in "0123456789abcdef" for c in v) for v in sig.values()),
            "帧摘要",
        )
        for mode in ("stop", "fly") if "fly" in sig else ("stop",):
            count[mode] += 1
            prefix = [*map(str, k), mode]
            for condition in corners:
                row = next(rows, None)
                check(
                    row is not None
                    and len(row) == 16
                    and row[:4] == prefix
                    and tuple(map(float, row[4:8])) == condition,
                    "交叉回放漏项或次序错误",
                )
                v = list(map(float, row[8:]))
                check(
                    all(map(math.isfinite, v))
                    and v[0] > 0.0
                    and v[1] >= 5.0 - 1.0e-8
                    and v[2] >= 8.0
                    and v[3] > 0.01
                    and 0 <= v[6] <= 3.0
                    and 0 <= v[7] <= 0.25,
                    "交叉回放安全门槛",
                )
                cbf, soft = int(row[12]), int(row[13])
                check(cbf >= soft >= 0, "交叉回放干预计数")
                ticks += cbf
                relaxed += soft
                n += 1
                for j, q in enumerate(v):
                    if q < lo[j]:
                        lo[j] = q
                    if q > hi[j]:
                        hi[j] = q
    check(
        next(rows, None) is None
        and count["stop"] == g["stop"] == 897
        and count["fly"] == g["fly"]
        and n == g["full_routes"] == (g["stop"] + g["fly"]) * 216,
        "交叉回放总数",
    )
    check(ticks == g["cbf_ticks"] and relaxed == g["relaxed_ticks"], "交叉回放干预合计")
    for field, v in (
        ("min_seconds", lo[0]),
        ("max_seconds", hi[0]),
        ("min_gap_mm", lo[1]),
        ("outside_mm", lo[2]),
        ("min_join_mps", lo[3]),
        ("peak_xy_mm", hi[6]),
        ("peak_yaw_deg", hi[7]),
    ):
        same(g[field], v, "交叉回放极值 " + field)


def trim32(result):
    tests = result["safety32"]
    tx = table("safety32/stop_queue.csv")
    wanted = set(
        product((("TRAJ_CTRL", 1), ("TRAJ_CTRL", 4), ("ARM_CMD", 1), ("SERVO_CMD", 1)), (0, 1))
    )
    check(
        len(tx) == len(wanted) == 8 and tests["tx_gate"] == dict(cases=8, pending=0, after_stop=0),
        "取消指令总数",
    )
    for row in tx:
        k = (row["name"], int(row["action"])), int(row["retry"])
        check(
            k in wanted
            and int(row["writes"]) == 2 - k[1]
            and row["pending"] == row["after_stop"] == "0",
            "发送锁与撤销",
        )
        wanted.remove(k)
    cases = table("safety32/preload.csv")
    modes = "ready no_ack cancel wheel x z axis grip token error epoch stale wrong_leg other_stop".split()
    check(
        len(cases) == 28
        and {(int(q["seed"]), q["mode"]) for q in cases} == set(product((0, 1), modes))
        and tests["preload"] == dict(cases=28, starts=2, aborts=26, unauthorized_starts=0),
        "预装故障覆盖",
    )
    for row in cases:
        begin, commit, start = [int(row[k + "_ms"]) for k in ("begin", "commit", "start")]
        ok = row["mode"] == "ready"
        check(
            0 < begin < commit
            and int(row["x_begin_cmm"]) >= int(row["x_commit_cmm"]) > 500
            and int(row["starts"]) == ok
            and int(row["aborts"]) == 1 - ok
            and (
                (start > commit and 0 <= int(row["x_start_cmm"]) <= 475)
                if ok
                else (start == 0 and row["x_start_cmm"] == "-1")
            ),
            "预装与实际放行分离",
        )
    h = tests["hover"]
    rows = table("safety32/hover.csv")
    cases = (
        (58.0, 0.29, 0.26),
        (58.0, 0.30, 0.0),
        (58.0, -1.0, 0.0),
        (58.0, 4.0, 0.0),
        (58.0, 0.5, 0.27),
        (75.0, 1.2, -0.65),
        (90.0, 0.0, 0.27),
        (90.0, -0.30, -0.27),
        (90.0, 4.0, 3.0),
        (90.0, 4.01, 0.0),
        (90.0, 0.80, -3.01),
    )
    expected = {(phase, *k) for phase, k in product((1, 4, 7, 10), cases)}
    check(len(rows) == h["cases"] == len(expected) == 44, "悬停精修覆盖")
    for row in rows:
        z, x, r = [float(row[k]) for k in ("z", "dx", "dr")]
        key = int(row["phase"]), z, x, r
        check(key in expected, "悬停相位")
        expected.remove(key)
        veto = abs(x) > 4.0 or abs(r) > 3.0 or (z < 75 and abs(r) >= 0.27)
        hold = abs(x) < 0.30 and abs(r) < 0.27
        kind = "veto" if veto else "hold" if hold else "xr" if r else "x"
        moved = not (veto or hold)
        check(
            row["kind"] == kind
            and int(row["commands"]) == moved
            and (int(row["duration_ms"]) > 0) == moved,
            "悬停指令",
        )
        same(float(row["actual_z"]), z, "等高悬停", 0.034)
        origin_x, origin_r = float(row["start_x"]), float(row["start_r"])
        same(origin_x, 20.0, "悬停初始 X", 0.350001)
        same(origin_r, 90.0, "悬停初始 R", 0.300001)
        same(float(row["r"]), origin_r + r * moved, "悬停 R", 0.035)
        same(float(row["x"]), origin_x + x * moved, "悬停 X", 0.035)
    check(sum(r["kind"] == "veto" for r in rows) == h["denied"] == 12, "精修拒绝")
    for k, name in (("x", "x_ms"), ("xr", "r_ms")):
        v = [int(r["duration_ms"]) for r in rows if r["kind"] == k]
        check(h[name] == [min(v), max(v)], "原位精修计时")
    q = tests["compensated"]
    rows = table("safety32/compensated.csv")
    check(
        len(rows) == q["cases"] == 12
        and {(int(c["seed"]), (float(c["r"]), float(c["x"])), int(c["positive"])) for c in rows}
        == set(product((0, 35), ((0.20, 0.20), (0.23, 0.40), (3.0, 3.0)), (0, 1))),
        "非零间隙组合",
    )
    for c in rows:
        check(
            int(c["approaches"]) == int(c["retracts"]) >= 6
            and int(c["precision"]) == 12 * int(c["positive"])
            and int(c["contacts"]) == 48
            and int(c["landings"]) == 24
            and abs(float(c["final_x_mm"])) < 0.03
            and 0 <= float(c["max_travel_x_mm"]) <= 5.0
            and float(c["min_travel_z_mm"]) >= 75
            and float(c["min_gap_mm"]) >= 5.0 - 1.0e-8
            and float(c["outside_mm"]) >= 8.0,
            "补偿后运动包络",
        )
    check(
        sum(values32(rows, "contacts")) == q["contacts"] == 576
        and sum(values32(rows, "precision")) == q["positive_steps"] == 72
        and max(values32(rows, "max_travel_x_mm")) == q["max_travel_x_mm"],
        "补偿试验合计",
    )


def contact_budget32(result, folder="chain32"):
    from collections import defaultdict

    data = result[folder]["contact_budget"]
    trials = table(f"{folder}/approaches.csv.gz")
    marks = table(f"{folder}/contacts.csv.gz")
    runs = table(f"{folder}/matches.csv")
    budget = table(f"{folder}/relaxation.csv")
    check(
        len(trials) == len(marks) == 62208
        and len(budget) == len(runs) == data["matches"] == 1296
        and (data["period_ms"], data["spin_ms"], data["hold_ms"]) == (4300, 550, 120),
        "夹放预算维度",
    )
    groups = defaultdict(list)
    cases = []
    for i, run in enumerate(runs):
        series = []
        previous = None
        origin = None
        sample = marks[i * 48 : (i + 1) * 48]
        for j, (row, mark) in enumerate(zip(trials[i * 48 : (i + 1) * 48], sample)):
            start, arm, jaw, done, move, cmd, index = [
                int(row[k])
                for k in (
                    "begin_ms",
                    "last_arm_ms",
                    "grip_ms",
                    "done_ms",
                    "axes_ms",
                    "cmd",
                    "index",
                )
            ]
            age = float(row["age_ms"])
            check(
                (int(row["seed"]), int(row["contact"])) == (i, j + 1)
                and 0 < start <= arm < jaw < done <= round(float(run["elapsed"]) * 1000)
                and jaw - arm <= move <= jaw - start
                and int(row["packets"]) >= 1
                and done - jaw >= 120
                and (previous is None or start >= previous)
                and round(float(mark["t_s"]) * 1000) == jaw,
                "夹放时序",
            )
            previous = done
            site = mark["site"]
            if site == "raw":
                check(
                    cmd == 1
                    and int(row["axis"]) == 0
                    and int(row["flags"]) & 8
                    and mark["color"] == "156"[index % 3]
                    and 550 <= age < 4180,
                    "分度可用窗口",
                )
                epoch = jaw - age - index * 4300
                if origin is None:
                    origin = epoch
                    same(origin, start + (i % 36 - 1) * 4300.0 / 12, "第一轮时基", 0.00001)
                same(epoch, origin, "跨轮转盘时基", 0.00001)
            else:
                check(
                    cmd == 2
                    and index == 0
                    and age == 0
                    and bool(int(row["flags"]) & 16) == (site == "tray"),
                    "托盘互锁标志",
                )
            tag = 0
            if site in ("rough", "stack"):
                tag = int(mark["ring"])
            if site == "tray" and j and sample[j - 1]["site"] in ("rough", "stack"):
                tag = int(sample[j - 1]["ring"])
            key = j + 1, tag
            groups[key].append(move)
            series.append(key)
        cases.append(series)
    g = table(f"{folder}/approach_groups.csv")
    check(len(groups) == len(g) == data["groups"], "夹放分组")
    fastest = {}
    for row, (k, v) in zip(g, sorted(groups.items())):
        check(
            k == (int(row["contact"]), int(row["ring"]))
            and int(row["trials"]) == len(v)
            and (min(v), statistics.median(v), max(v))
            == (int(row["min_ms"]), float(row["median_ms"]), int(row["max_ms"])),
            "夹放分组统计",
        )
        fastest[k] = min(v)
    for i, run in enumerate(runs):
        row = budget[i]
        a, _, b, _ = run["code"].split("+")
        spans = [fastest[k] + 120 for k in cases[i]]
        free = sum(spans)
        extra = 0
        # A three-mark colour permutation advances by one or two steps
        # each time. Maximise over the constraints 1->2, 2->3 and 1->3.
        # The sum of both positive adjacent lower bounds is always
        # dominated by the direct nonadjacent span (one less 3630 ms).
        for offset, colors in ((0, a), (24, b)):
            delta = ("156".index(colors[1]) - "156".index(colors[0])) % 3
            t = delta * 4300
            d1 = sum(spans[offset + 1 : offset + 3])
            d2 = sum(spans[offset + 3 : offset + 5])
            extra += max(0, t - 3630 - d1, t - 3630 - d2, 2 * t - 3630 - d1 - d2)
        est = (
            free - 48 * 120,
            free + 24000,
            extra,
            free + extra + 24000,
            free + extra + round(float(run["drive"]) * 1000),
        )
        check(int(row["seed"]) == i and row["code"] == run["code"], "夹放预算任务码")
        for key, val in zip(
            (
                "approach_s",
                "free_drive24_s",
                "index_s",
                "windows_drive24_s",
                "windows_recorded_drive_s",
            ),
            est,
        ):
            same(float(row[key]), val * 0.001, "夹放预算 " + key, 1.0e-6)
    for k in (
        "approach_s",
        "free_drive24_s",
        "index_s",
        "windows_drive24_s",
        "windows_recorded_drive_s",
    ):
        v = values32(budget, k)
        for tag, fn in (
            ("min", min),
            ("max", max),
            ("median", statistics.median),
            ("mean", statistics.mean),
        ):
            same(fn(v), data["times"][k][tag], "夹放预算汇总", 1.0e-6)

    # Rebuild the contact schedule by enumerating complete index intervals.
    # This independent audit deliberately does not use a modulo jump solver.
    actual = table(f"{folder}/stages.csv.gz")
    ledger = table(f"{folder}/phase_budget.csv")
    samples = defaultdict(list)
    proof = data["phase"]
    check(proof["cases"] == len(runs) and len(ledger) == len(runs) * 10, "停窗预算维度")
    for n, r in enumerate(ledger):
        i = n // 10
        policy = "known" if n % 10 < 5 else "observe"
        pct = (100, 90, 80, 75, 70)[n % 5]
        check((int(r["seed"]), r["policy"], int(r["axis_pct"])) == (i, policy, pct), "停窗预算次序")
        # Work in 1/300 ms, preserving one-twelfth-period phase offsets.
        drive = [round(float(row["drive"]) * 1000) * 300 for row in actual[i * 8 : i * 8 + 8]]
        end = sum(drive[:2])
        onset = end + (i % 36 - 1) * 107500
        color = runs[i]["picks"]
        extra = 0
        first = []
        for j, key in enumerate(cases[i]):
            if j in (6, 18, 24, 30, 42):
                end += drive[2 + (6, 18, 24, 30, 42).index(j)]
            arrival = end
            end += fastest[key] * pct * 3
            if j % 24 in (0, 2, 4):
                slot = "156".index(color[j // 24 * 3 + j % 24 // 2])
                for index in range(slot - 12, 54, 3):
                    opened = onset + (4300 * index + 550) * 300
                    if opened + 3630 * 300 <= end:
                        continue
                    if j % 24 == 0 and policy == "observe" and arrival > opened:
                        continue
                    if j % 24 == 0:
                        first.append(index)
                    check(index <= int(trials[48 * i + j]["index"]), "停窗预算晚于实际窗口")
                    extra += max(0, opened - end)
                    end = max(end, opened)
                    break
                else:
                    raise ValueError("停窗序列错误")
            end += 120 * 300
        end += drive[7]
        check(
            first == [int(r["raw1_index"]), int(r["raw2_index"])]
            and end <= round(float(runs[i]["elapsed"]) * 1000) * 300,
            "两轮首窗",
        )
        same(float(r["total_s"]), end / 300000, "停窗预算整局", 1.0e-6)
        same(float(r["index_wait_s"]), extra / 300000, "停窗预算等待", 1.0e-6)
        samples[policy + "_" + str(pct)].append((float(r["total_s"]), float(r["index_wait_s"])))
    check(samples.keys() == proof["times"].keys(), "停窗预算情景")
    for key, series in samples.items():
        total, waiting = zip(*series)
        check(
            proof["times"][key]
            == dict(
                min=min(total),
                median=statistics.median(total),
                max=max(total),
                median_wait=statistics.median(waiting),
                le112=sum(t <= 112.0 for t in total),
                le132=sum(t <= 132.0 for t in total),
            ),
            "停窗预算汇总",
        )


def chain32(result, folder="chain32"):
    from itertools import permutations

    data = result[folder]
    dock = 2080 if folder == "default32" else 2135
    info = data["reference"]
    check(
        info["dock"] == dock
        and info["gate"] == 75
        and info["tray_r"] == 198
        and info["work_z"] == 40
        and info["servo_ms"] == 120
        and info["phase_count"] == 36
        and info["period_s"] == 4.30
        and info["spin_s"] == 0.55,
        "双控制器回放工况",
    )
    rows = table(f"{folder}/matches.csv")
    contacts = table(f"{folder}/contacts.csv.gz")
    stages = table(f"{folder}/stages.csv.gz")
    orders = ["".join(p) for p in permutations("156")]
    rings = ["".join(p) for p in permutations("123")]
    expected = ["+".join(p) for p in product(orders, rings, orders, rings)]
    check(
        [r["code"] for r in rows] == expected
        and len(rows) == data["total"] == data["strict_order"] == 1296,
        "1296 个任务码全排列",
    )
    check(
        len(contacts) == data["contacts"] == 62208 and len(stages) == data["visits"] == 10368,
        "实测动作与站数",
    )
    fields = ("drive", "axes", "wait", "grip", "other", "overlap")
    for i, r in enumerate(rows):
        a, b, c, d = r["code"].split("+")
        check(
            int(r["seed"]) == i
            and r["picks"] == a + c
            and int(r["zone"]) == 1 + (i // 36 + i % 36) % 2
            and int(r["lag_ms"]) == 20 + 10 * ((i // 2) % 5)
            and int(r["phase_ms"]) == i % 10 + 1,
            "实抓顺序与种子",
        )
        check(
            int(r["contacts"]) == 48
            and int(r["tray_landings"]) == 24
            and int(r["preturns"]) == 12
            and float(r["lead_z_mm"]) >= 9.95
            and float(r["lead_r_deg"]) > 17.9
            and r["fly"] == "True"
            and int(r["starts"]) == 7
            and int(r["ticks"]) == int(r["ops"]) > 0
            and int(r["ticks"]) * 10 <= int(r["sweep_ms"]) < int(r["ticks"]) * 10 + 10
            and float(r["min_gap"]) >= 5.0 - 1.0e-8
            and float(r["outside_zone"]) >= 8.0
            and 0 <= float(r["x_max"]) <= 5.0
            and float(r["z_min"]) >= 75.0
            and int(r["guard_ms"]) > 0
            and float(r["release_mps"]) < 0.001
            and float(r["release_rads"]) < 0.005
            and all(
                int(r[k]) == 0
                for k in (
                    "ack_failures",
                    "disables",
                    "tx_drops",
                    "tray_collision",
                    "aborts",
                    "nudges",
                )
            ),
            "整局互锁",
        )
        visits = stages[8 * i : 8 * (i + 1)]
        check(
            [v["stage"] for v in visits] == LEGS32 and all(int(v["seed"]) == i for v in visits),
            "复盘八段",
        )
        for v in visits:
            same(
                sum(float(v[k]) for k in fields[:-1]) - float(v["overlap"]),
                float(v["total"]),
                "八段计时",
                3.0e-6,
            )
            check(
                int(v["recent_index"]) in (0, 1)
                and (not int(v["recent_index"]) or v["stage"].startswith("RAW_PICK_")),
                "到站分度确认",
            )
        for k in (*fields, "windows", "onsets", "recent_index", "total"):
            same(
                sum(values32(visits, k)),
                float(r[k if k != "total" else "elapsed"]),
                "整局计时 " + k,
                2.0e-6,
            )
        same(
            float(r["elapsed"]) - float(r["wait"]) - float(r["other"]),
            float(r["no_wait_s"]),
            "等待对照",
            2.0e-6,
        )
        same(
            float(r["no_wait_s"]) - float(r["drive"]) + 24.0,
            float(r["no_wait_drive24_s"]),
            "理想行车对照",
            2.0e-6,
        )
        # Reconstruct each transfer independently, including the first
        # batch's colour -> storage ring map and the second layer.
        homes = dict(zip(a, b))
        t = 0.0
        j = 0
        for batch, (colors, rough) in enumerate(((a, b), (c, d)), 1):
            for src, dst in (
                ("raw", "tray"),
                ("tray", "rough"),
                ("rough", "tray"),
                ("tray", "stack"),
            ):
                for slot, color in enumerate(colors):
                    ring = int(homes[color] if dst == "stack" else rough[slot])
                    for site in src, dst:
                        mark = contacts[48 * i + j]
                        j += 1
                        check(
                            int(mark["seed"]) == i
                            and int(mark["contact"]) == j
                            and mark["site"] == site
                            and mark["color"] == color
                            and int(mark["slot"]) == slot
                            and int(mark["ring"]) == ring
                            and t < float(mark["t_s"]) <= float(r["elapsed"]),
                            "独立夹放次序",
                        )
                        t = float(mark["t_s"])
                        angle, x = 90.0, 20.0
                        if site == "raw":
                            x = 2370.0 - dock - 35.0 - 180.0
                        if site == "tray":
                            angle = 198.0
                        elif site in ("rough", "stack"):
                            angle += math.degrees(math.atan2(150.0 * (ring - 2), 200.0))
                            x = 70.0 if ring != 2 else 20.0
                        z = {
                            "tray": 109.0,
                            "raw": 40.0,
                            "rough": 6.0,
                            "stack": 6.0 if batch == 1 else 66.0,
                        }[site]
                        check(
                            abs(float(mark["z_mm"]) - z) < 0.36
                            and abs(float(mark["x_mm"]) - x) < 0.36
                            and abs(float(mark["r_deg"]) - angle) < 0.31,
                            "独立夹放坐标",
                        )
    for name in ("timing", "optimistic"):
        for key, d in data[name].items():
            v = values32(rows, key)
            check(min(v) >= 0, "负用时")
            for k, func in (
                ("min", min),
                ("median", statistics.median),
                ("max", max),
                ("mean", statistics.mean),
                ("p95", lambda seq: sorted(seq)[1231]),
            ):
                same(func(v), d[k], "整局 " + key + " " + k, 1.1e-6)
    for k, col in (
        ("drive_ticks", "ticks"),
        ("poses", "ops"),
        ("sweep_ms", "sweep_ms"),
        ("landings", "tray_landings"),
        ("preturns", "preturns"),
        ("windows", "windows"),
        ("onsets", "onsets"),
        ("recent_index", "recent_index"),
        ("arm_fe", "fe"),
        ("correction_groups", "corrections"),
        ("tray_guard_ms", "guard_ms"),
        ("cbf_relaxed", "cbf_relaxed"),
        ("tx_drops", "tx_drops"),
        ("ack_failures", "ack_failures"),
        ("tray_collision", "tray_collision"),
        ("z_disables", "disables"),
    ):
        same(sum(values32(rows, col)), data[k], "整局累计 " + k)
    for k, col in (
        ("min_gap_mm", "min_gap"),
        ("outside_mm", "outside_zone"),
        ("min_z_mm", "z_min"),
        ("min_preturn_z_mm", "lead_z_mm"),
        ("min_preturn_r_deg", "lead_r_deg"),
    ):
        same(min(values32(rows, col)), data[k], "整局最小 " + k)
    for k, col in (
        ("max_release_mps", "release_mps"),
        ("max_release_rads", "release_rads"),
        ("max_x_mm", "x_max"),
        ("max_dock_mm", "dock_error"),
        ("max_bus_reserved_us", "bus3_peak_us"),
    ):
        same(max(values32(rows, col)), data[k], "整局最大 " + k)
    t = values32(rows, "elapsed")
    check(
        data["le112"] == sum(v <= 112 for v in t)
        and data["le132"] == sum(v <= 132 for v in t)
        and data["zone1"] == data["zone2"] == 648
        and data["collisions"] == 0,
        "整局达标次数",
    )
    same(180 - max(t), data["margin_s"], "整局余量", 1.0e-6)
    for name, func in (("fastest", min), ("slowest", max)):
        rec = read(f"{folder}/extremes.json")[name]
        same(rec[0]["elapsed"], func(t), "极值样本")
        same(rec[1]["totals"]["total_s"], func(t), "极值复盘")


def world32(result):
    """Rebuild the transfer ledger and the fixed-station geometry from independent rows."""
    from itertools import permutations

    data = result["world32"]
    rows = table("world32/matches.csv")
    contacts = table("world32/contacts.csv.gz")
    stages = table("world32/stages.csv.gz")
    fixes = table("world32/vision.csv.gz")
    ops = table("world32/corrections.csv.gz")
    orders = ["".join(p) for p in permutations("156")]
    rings = ["".join(p) for p in permutations("123")]
    expected = ["+".join(p) for p in product(orders, rings, orders, rings)]
    check(
        [r["code"] for r in rows] == expected
        and len(rows) == data["total"] == data["strict_order"] == 1296,
        "任务码独立清点",
    )
    check(
        len(contacts) == data["contacts"] == 62208
        and len(stages) == 10368
        and len(fixes) == 7776
        and len(ops) == 5184
        and data["dock"] == 2080
        and data["work_z"] == 40
        and data["gate"] == 75
        and data["view_z"] == 140
        and abs(data["calibration_length_mm"] - 180.0) < 1.0,
        "视觉整局基准",
    )
    first = read("world32/first_run.json")
    check(
        first["lost"] == 0 and first["status"] == "finished" and len(first["stages"]) == 8,
        "示例复盘",
    )
    axes = ("drive", "axes", "grip", "wait", "other", "overlap", "total")
    error = ("raw_mm", "abs_mm", "stack_mm", "regrip_mm")
    for seed, row in enumerate(rows):
        a, b, c, d = row["code"].split("+")
        check(
            int(row["seed"]) == seed
            and row["order"] == a + c
            and int(row["zone"]) == 1 + (seed // 36 + seed % 36) % 2
            and int(row["lag_ms"]) == 20 + 10 * ((seed // 2) % 5)
            and int(row["phase_ms"]) == seed % 10 + 1,
            "视觉整局扰动与取料",
        )
        check(
            int(row["contacts"]) == 48
            and int(row["tray_landings"]) == 24
            and int(row["pre_turns"]) == 12
            and int(row["nav_updates"]) == int(row["ops_messages"]) > 0
            and int(row["nav_updates"]) * 10
            <= int(row["sweep_ms"])
            < int(row["nav_updates"]) * 10 + 10
            and float(row["min_gap_mm"]) >= 5.0 - 1.0e-8
            and float(row["outside_mm"]) >= 8.0
            and 0 <= float(row["drive_x_mm"]) <= 5.0
            and float(row["drive_z_mm"]) >= 75.0
            and int(row["guard_ms"]) > 0
            and int(row["tray_collision"]) == 0
            and int(row["nudges"]) >= 0
            and 0 < float(row["total_s"]) < 180.0,
            "视觉整局互锁",
        )
        visits = stages[8 * seed : 8 * (seed + 1)]
        check(
            [q["stage"] for q in visits] == LEGS32 and all(int(q["seed"]) == seed for q in visits),
            "视觉整局复盘顺序",
        )
        bounds = {}
        t = 0.0
        for n, q in enumerate(visits):
            same(
                sum(float(q[k]) for k in axes[:5]) - float(q["overlap"]),
                float(q["total"]),
                "视觉分段计时",
                3.0e-6,
            )
            check(
                min(float(q[k]) for k in axes) >= 0
                and int(q["windows"]) >= 0
                and int(q["onsets"]) >= 0,
                "视觉分段非负",
            )
            bounds[q["stage"]] = (t, t + float(q["total"]))
            t += float(q["total"])
            if seed == 0:
                sample = first["stages"][n]
                check(sample["stage"] == q["stage"], "示例工位")
                for k in axes:
                    same(float(q[k]), sample[k + "_s"], "示例耗时")
        for k in axes:
            same(sum(values32(visits, k)), float(row[k + "_s"]), "视觉整局计时", 3.0e-6)
        same(sum(values32(visits, "onsets")), float(row["onsets"]), "起转撤销次数")
        frames = fixes[6 * seed : 6 * (seed + 1)]
        check(
            int(row["frames"]) >= 24 and int(row["fixes"]) == 6 and int(row["ops"]) == 4,
            "定点相机采集",
        )
        for n, q in enumerate(frames):
            check(
                int(q["seed"]) == seed
                and q["stage"] == LEGS32[(2, 2, 3, 5, 5, 6)[n]]
                and q["phase"] == ("reobserve" if n in (1, 4) else "register")
                and int(q["frames"]) == 4
                and 3 <= int(q["inliers"]) <= 4
                and 0 <= float(q["span_px"]) < 0.8
                and 0 <= float(q["std_px"]) < 0.35
                and 80 <= float(q["window_ms"]) <= 120
                and 0 <= float(q["rms_px"]) < 10
                and 0 <= float(q["max_fit_px"]) < 10
                and q["occluded"] in ("0", "1")
                and int(q["prior"]) == int(n == 5),
                "四帧对齐与二层先验",
            )
        check(int(row["prior"]) == int(frames[-1]["prior"]), "二层先验计数")
        for n, q in enumerate(ops[4 * seed : 4 * (seed + 1)]):
            check(
                int(q["seed"]) == seed
                and q["stage"] == LEGS32[(2, 3, 5, 6)[n]]
                and math.hypot(float(q["dx_mm"]), float(q["dy_mm"])) < 55
                and abs(float(q["dyaw_deg"])) < 5,
                "视觉定位修正",
            )
        # Slot order follows the task code. A storage ring is permanently assigned
        # by batch one. Ring 1 has positive forward offset at both fixed stations.
        last = 0.0
        home = dict(zip(a, b))
        saved = {}
        peaks = {k: 0.0 for k in (*error, "largest_x_mm")}
        released = {}
        for j, q in enumerate(contacts[48 * seed : 48 * (seed + 1)]):
            layer, step = divmod(j, 24)
            action, pair = divmod(step, 6)
            slot, release = divmod(pair, 2)
            site = (("raw", "tray"), ("tray", "rough"), ("rough", "tray"), ("tray", "storage"))[
                action
            ][release]
            stage = LEGS32[1 + layer * 3 + (0, 1, 1, 2)[action]]
            color = (c if layer else a)[slot]
            ring = (
                int(home[color])
                if site == "storage"
                else int((d if layer else b)[slot])
                if site == "rough"
                else 0
            )
            t = float(q["t_s"])
            check(
                int(q["seed"]) == seed
                and int(q["contact"]) == j + 1
                and q["site"] == site
                and q["stage"] == stage
                and q["color"] == color
                and int(q["closing"]) == 1 - release
                and int(q["slot"]) == (slot if site == "tray" else -1)
                and int(q["ring"]) == ring
                and last < t
                and bounds[stage][0] - 2.0e-6 <= t <= bounds[stage][1] + 2.0e-6,
                "实物账本次序",
            )
            last = t
            z, x, r, yaw = (float(q[k]) for k in ("z_mm", "x_mm", "r_deg", "heading_rad"))
            expected_z = {
                "raw": 40.0,
                "tray": 109.0,
                "rough": 6.0,
                "storage": 66.0 if layer else 6.0,
            }[site]
            check(
                abs(z - expected_z) < 0.36
                and 0 <= x <= 85.0
                and 0 <= r <= 360.0
                and math.isfinite(yaw),
                "夹爪目标与行程",
            )
            angle = yaw + math.radians(r - 180.0)
            jaw = (
                float(q["body_x_mm"]) + 35 * math.sin(yaw) + (180 + x) * math.cos(angle),
                float(q["body_y_mm"]) - 35 * math.cos(yaw) + (180 + x) * math.sin(angle),
            )
            check(
                math.dist(jaw, (float(q["jaw_x_mm"]), float(q["jaw_y_mm"]))) < 1.0e-7,
                "独立正运动学",
            )
            delta = dist = 0.0
            if site == "tray":
                check(abs(x - 20.0) < 0.36 and abs(r - 198.0) < 0.31, "实物托盘坐标")
            elif site == "raw":
                dist = math.dist(jaw, (2370, 1200))
                check(dist < 1.0 and x <= 77.4, "料盘抓取误差")
                peaks["raw_mm"] = max(peaks["raw_mm"], dist)
                peaks["largest_x_mm"] = max(peaks["largest_x_mm"], x)
            else:
                along = 900 + ring * 150
                target = (75, along) if site == "rough" else (along, 2325)
                dist = math.dist(jaw, target)
                key = site, ring
                if not release or (layer and site == "storage"):
                    check(key in saved and saved[key][0] == color, "回抓或码放颜色")
                    delta = math.dist(jaw, saved.pop(key)[1])
                    label = "regrip_mm" if not release else "stack_mm"
                    peaks[label] = max(peaks[label], delta)
                    check(delta < (3.0 if not release else 1.95), "相对首层偏差")
                if release:
                    check(key not in saved and dist < 1.95, "落点偏差")
                    saved[key] = color, jaw
                    released[stage, ring] = dist
                    peaks["abs_mm"] = max(peaks["abs_mm"], dist)
            same(dist, float(q["distance_mm"]), "圆心距离")
            same(delta, float(q["relative_mm"]), "回抓与二层距离")
        check(set(saved) == {("storage", k) for k in (1, 2, 3)}, "暂存位清点")
        errors = []
        for n, q in enumerate(frames):
            expected_source = (
                "before_drop" if n in (1, 4) else "paper" if n == 5 else "registration"
            )
            check(q["reference"] == expected_source, "回观依据")
            for ring in (1, 2, 3):
                value = q["k%d_mm" % ring]
                if expected_source == "registration":
                    check(value == "", "禁止把配准残差当偏心")
                else:
                    actual = released["STORAGE_1" if n == 5 else q["stage"], ring]
                    check(0 <= float(value) < 4.0, "回拍偏心范围")
                    errors.append(abs(float(value) - actual))
        check(len(errors) == 9, "回拍环数")
        same(max(errors), float(row["review_mm"]), "回拍与落点差")
        for k, v in peaks.items():
            same(v, float(row[k]), "逐件极值 " + k)
    review = values32(rows, "review_mm")
    check(data["review_samples"] == 11664, "回拍样本")
    for k, fn in (
        ("min", min),
        ("median", statistics.median),
        ("max", max),
        ("mean", statistics.mean),
        ("p95", lambda seq: sorted(seq)[1231]),
    ):
        same(fn(review), data["review_error_mm"][k], "回拍对照")
    for group, keys in (("times", tuple(k + "_s" for k in axes)), ("error_on_worst_item", error)):
        check(set(data[group]) == set(keys), "视觉整局指标")
        for key in keys:
            v = values32(rows, key)
            check(min(v) >= 0, "视觉整局非负")
            for k, func in (
                ("min", min),
                ("median", statistics.median),
                ("max", max),
                ("mean", statistics.mean),
                ("p95", lambda seq: sorted(seq)[1231]),
            ):
                same(func(v), data[group][key][k], "视觉整局 " + key + " " + k, 1.1e-6)
    for k, col in (
        ("updates", "nav_updates"),
        ("sweep_ms", "sweep_ms"),
        ("frames", "frames"),
        ("fixes", "fixes"),
        ("landings", "tray_landings"),
        ("preturns", "pre_turns"),
        ("ground_prior", "prior"),
        ("onsets", "onsets"),
        ("nudges", "nudges"),
        ("corrections", "ops"),
        ("tray_collision", "tray_collision"),
    ):
        same(sum(values32(rows, col)), data[k], "视觉整局累计 " + k)
    for k, col in (
        ("min_gap_mm", "min_gap_mm"),
        ("outside_mm", "outside_mm"),
        ("min_z_mm", "drive_z_mm"),
    ):
        same(min(values32(rows, col)), data[k], "视觉整局最小 " + k)
    for k, col in (("max_x_mm", "drive_x_mm"), ("peak_raw_x_mm", "largest_x_mm")):
        same(max(values32(rows, col)), data[k], "视觉整局最大 " + k)
    elapsed = values32(rows, "total_s")
    check(
        data["le112"] == sum(v <= 112 for v in elapsed)
        and data["le132"] == sum(v <= 132 for v in elapsed)
        and data["collisions"] == 0,
        "视觉整局时限",
    )
    same(180 - max(elapsed), data["margin_s"], "视觉整局余量", 1.0e-6)


def console32(result):
    views = result["web"]
    check(
        [r["width"] for r in views] == [1440, 1024, 768, 390, 360]
        and all(
            r["operations"] == 56
            and r["posts"] == 90
            and r["drag_events"] == 91
            and r["drag_requests"] == 2
            and r["preview"]
            == dict(success=2, rejected=9, commands=0, parallel_stop=True, late_rejected=True)
            for r in views
        ),
        "页面操作与草稿隔离",
    )


def audit():
    host = read("summary.json")
    system = read("humble/summary.json")
    check(host["source_sha256"] == system["source_sha256"] == source_hash(), "已验收源码")
    check(host["passed"] == list(STAGES) and system["passed"] == ["humble"], "阶段列表")
    check(host["harness_sha256"] == system["harness_sha256"] == harness_hash(), "验收脚本")
    original = read("comparison/v31/summary.json")
    check(
        original["passed"] == original["planned"] == list(STAGES[:20])
        and original["full_suite"]
        and not original["failures"]
        and not original["hardware"],
        "V3.1 原始 20 阶段",
    )
    check(
        host["planned"] == host["passed"]
        and host["full_suite"]
        and system["planned"] == system["passed"],
        "实际阶段",
    )
    patch31(read("patch31/result.json"), read("humble/result.json")["patch31_linux"])
    for info in [host, system]:
        check(not info["hardware"] and not info["failures"], "回归执行")
        results = {name: read(name + "/result.json") for name in info["passed"]}
        gates = evaluate(results)
        check(gates == info["gates"], "验收门槛统计")
        check([k for k, v in gates.items() if not v["ok"]] == info["outside"], "未达项")
        check(info["all_requested_gates"] == (info["full_suite"] and not info["outside"]), "总状态")
        if "humble" in results:
            check(
                results["humble"]["camera"]["wrist"]["available"]
                and all(r["window_error"] == 0 for r in results["humble"]["native"]["native"]),
                "ARM64 局部解码",
            )
            kernel = read("humble/cost.json")
            check(
                kernel["machine"] == "aarch64"
                and kernel["same_values"] == 11000
                and kernel["source_sha256"] == host["source_sha256"],
                "ARM64 直接测量",
            )
            trace = (EVIDENCE / "humble/kernel.log").read_text("utf8")
            check(
                "Standalone ELF linkage OK" in trace
                and "libjpeg.so" in trace
                and "R1_GUEST_STATUS=0" in trace,
                "ARM64 独立链接",
            )
            for name in ("deploy/native.py", "tests/kernel_cost.py"):
                check(
                    hashlib.sha256((ROOT / name).read_bytes()).hexdigest() + "  " + name in trace,
                    name,
                )
            screen = results["humble"]["gtk"]
            check(screen == read("humble/gtk.json"), "GTK")
            check(
                screen["stale_ignored"]
                and screen["measurements"] == 144
                and screen["resets"] == len(screen["samples_ms"]) == 12,
                "跨局验证",
            )
            same(max(screen["samples_ms"]), screen["sampled_ms"], "切页时延")
            entry = results["humble"]["entry"]
            check(
                entry["epoch_wrap"] and entry["prior_code_cleared"] and entry["origin"] == "pd1",
                "PD1",
            )
        else:
            for name, digest in results["protocol"]["documents"].items():
                check(hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, name)
            check(
                results["protocol"]["external"]
                == {
                    "F429-V6.2": dict(
                        checked=92,
                        sha256="cbbdc0d553343a39f7e7c2302f776ff3d54226820219faa63cc69a20fb4e3fca",
                    ),
                    "01OPS-V3.1": dict(
                        checked=3,
                        sha256="e4fb9d605e59810f05e71b08c3be2eaa51665529ccd9c658229278dcafb9b37f",
                    ),
                },
                "两份未修改的外部 ZIP",
            )
            retiming()
            kernel_cost()
            latency(results)
            movement(results)
            check(event_pair32(results) == read("comparison/events.json"), "原版计时对照")
            motion32(results)
            percent32(results)
            controls32(results)
            rescan32(results)
            optical32(results)
            grid32(results)
            trim32(results)
            chain32(results)
            contact_budget32(results)
            chain32(results, "default32")
            contact_budget32(results, "default32")
            world32(results)
            console32(results)
            docking(results)
            visual(results)
            commission_rest32(results)
            inspect_handoff(results)
            reference = compare_decode(results)
            camera_pipeline(results, reference)
            camera_pipeline(results)
    print("PASS archived data consistent, including non-passing thresholds", flush=True)
    print("Host outside:", ", ".join(host["outside"]) or "none", flush=True)
    print("Humble outside:", ", ".join(system["outside"]) or "none", flush=True)


if __name__ == "__main__":
    audit()
