"""Native C11 regression and firmware-bound Cortex-M3 timing gates.

Use --m3 to require a live offline AXF replay. Without its three optional
Python libraries the original recorded instruction counts are still checked.
All compiler products live in a fresh directory outside the release tree.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid

sys.dont_write_bytecode = True
from cycle_model import WEIGHTS, recalculate
from rebuild import NAME

ROOT = Path(__file__).resolve().parents[1]
CASES = ("golden POSE", "CNDTR 50000", "460800 baud", "461538 baud", "R11 direction=2", "fixed point",
         "origin bursts 460800", "origin bursts 461538", "16 x 350 ms", "100 ms fast wrap",
         "standby b53=", "matched no-command", "IMU resync", "double reference", "explicit IMU",
         "A/B both", "calibration finite", "SO2 axes 40", "lever (50,-30)", "signed SO2 arcs 288",
         "DC +0.60", "PP gate", "TX abort", "2000 ms gap", "gap boundary", "Flash W1C",
         "OPS-LINK v2 complete")


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def check_m3_data():
    d = json.loads((ROOT/"validation/m3.json").read_text(encoding="utf-8"))
    firmware = (ROOT/"firmware"/(NAME+".axf")).read_bytes()
    require(d["axf_sha256"] == hashlib.sha256(firmware).hexdigest(), "stale M3 evidence")
    require(d["startup"]["sysclk_hz"] == 72000000 and d["weights"] == WEIGHTS, "clock/cost model")
    require(d["startup"]["ccmr1_low"] == [0x61,0x61] and d["startup"]["exti_after_timers"] and
            d["flash"]["w1c"] == [0x34,0x34] and d["flash"]["cal_byte_reads"] == 432,
            "TIM1/TIM2, EXTI order and volatile Flash readback")
    patch = d["patch"]
    axes = patch["axes_deg_axis_xcmm_ycmm_errmm"]
    require(len(axes) == 10 and axes[2][:4] == [90,0,0,100005] and
            all(0 <= sample[4] < 0.1 for sample in axes) and
            (patch["dc_admitted_ms"],patch["failed_tx"],patch["abort_ms"]) == (500,6,107) and
            patch["p_after"] == [10000000,0,305000000,4000000] and
            all(patch["p_before"][i] < patch["p_after"][i] for i in (2,3)), "compiled V3.1 checks")
    print("PASS AXF SO2, DC window, TX failure recovery, 2 s gap, CC1S, EXTI order and Flash W1C")
    require(d["startup"]["usart_brr"] == [625, 78] and d["startup"]["nvic_group"] == 4 and
            d["startup"]["priorities"] == [0, 1, 2, 3] and d["startup"]["irq_wrap_counts"] == [7, 1] and
            d["startup"]["rx_dma_bytes"] == [64, 128], "peripheral setup")
    require(d["wire_goldens"] == {"OPS_POSE": 38, "OPS_ACK": 42, "OPS_CMD": 38}, "compiled codec")
    require(d["dma_races"] == {"channels": [5, 6], "count_wrap": True, "copy_arrival": True,
                               "copy_basepri": 32}, "DMA sampling race")
    require(d["dma_crosscheck"]["pairs_per_run"] >= 160, "missing DMA cross-check")
    for sign in (-1, 1):
        for angle in (90, 180, 360):
            r = d["lever"][str(sign*angle)]
            steps = angle*128//90
            require(r["steps"] == [4*sign*steps, 8*sign*steps] and r["poses"] == (steps+9)//10 and
                    len(r["peak_abs_cmm"]) == 2 and all(0 <= x < 5 for x in r["peak_abs_cmm"]) and
                    r["P_peak_mm"] > 100, "compiled lever")
        row = d["dropout"][str(sign)]
        require(row["poses"] == 35 and abs(row["yaw_mdeg"]*sign - 683593.75) < 4 and
                row["fault_ms"] == [220, 300], "350 ms full sensor loss")
    require(d["flash"]["page_erases"] == ["0x800f800", "0x800fc00"] and
            d["flash"]["program_halfwords"] == 36 and len(d["flash"]["reboots"]) == 2 and
            d["flash"]["hwt101_tx"] == ["ffaa6988b5", "ffaa480100", "ffaa6988b5", "ffaa480000",
                                        "ffaa760000"], "compiled Flash/calibration")
    profiles = d["zero"]["profiles"]
    require(d["zero"]["moving_cases"] == len(profiles) == 54 and
            len({(x["kind"], x["sign"], x["age_ms"]) for x in profiles}) == 54, "moving zero coverage")
    for item, maximum in [("entry", "zero_moving_max"), ("dispatch", "dispatch_moving_max")]:
        rows = [x[item] for x in profiles]
        require(all(r == recalculate(r) and 0 < r["sensitivity_cycles"] < 1440 for r in rows) and
                d["zero"][maximum] == max(rows, key=lambda r:r["weighted_cycles"]), maximum)
    print("PASS recorded AXF goldens, startup, RX races, lever, outage, Flash and IMU calibration")
    for k in ("zero_locked", "zero_wrap", "zero_moving_max", "dispatch_locked",
              "dispatch_moving_max", "full_locked_tick"):
        row = d["zero"][k]
        bound = 72000 if k == "full_locked_tick" else 1440
        c = row["weighted_cycles"]
        high = row["sensitivity_cycles"]
        require(row == recalculate(row) and 0 < row["instructions"] <= c <= high < bound, k)
        print(f"PASS recorded M3 {k}: {c}/{bound} weighted cycles, {c/72:.3f} us estimate, sensitivity {high}")
    for k in ("constant", "variable", "every_ms", "plus_burst", "lever_burst"):
        for stage in ("ordinary", "projection", "commit"):
            row = d["bridge"][k][stage]
            c = row["weighted_cycles"]
            high = row["sensitivity_cycles"]
            require(row == recalculate(row) and 0 < row["instructions"] <= c <= high < 72000,
                    f"{k} {stage} budget")
        print(f"PASS recorded M3 350 ms {k}: {c}/72000 weighted cycles, {c/72:.3f} us estimate, sensitivity {high}")


def regression(args, tmp):
    cc = args.cc
    flags = ["-std=c11", "-Wall", "-Wextra", "-Wshadow", "-Wdouble-promotion",
             "-Werror", "-DOPS_HOST", "-Itests/mocks", "-IApp", "-ICore/Inc"]
    subprocess.run([cc, "--version"], check=True)
    units = [f.relative_to(ROOT).as_posix() for f in sorted((ROOT/"App").glob("*.c"))]
    units.extend(("Core/Src/usart.c", "Core/Src/stm32f1xx_it.c"))
    subprocess.run([cc, *flags, "-O2", "-fsyntax-only", *units], cwd=ROOT, check=True)
    # Both reciprocal inputs must fail at compile time if their guards regress.
    for macro in ("OPS9_R_GZ", "OPS9_R_ZUPT"):
        code = f'#include "app_config.h"\n#undef {macro}\n#define {macro} 1U\n#include "imu.c"\n'
        result = subprocess.run([cc, *flags, "-x", "c", "-fsyntax-only", "-"], cwd=ROOT,
                                input=code.encode(), capture_output=True)
        require(result.returncode and b"reciprocal53 denominator" in result.stderr,
                f"negative compile guard failed: {macro}")
    print(f"PASS {len(units)} independent source checks and both negative reciprocal builds", flush=True)
    variants = [("optimized", ["-O2"])]
    if not args.no_ubsan:
        variants.append(("UBSan trap", ["-O2", "-fsanitize=undefined",
                                       "-fsanitize-undefined-trap-on-error",
                                       "-fno-sanitize-recover=all"]))
    prev = None
    for label, options in variants:
        exe = tmp/"ops_tests.exe"
        print(f"Running {label}", flush=True)
        # Keep paths seen by MinGW ld ASCII when a shared parent is Unicode.
        output_arg = str(exe) if str(exe).isascii() else os.path.relpath(exe, ROOT)
        subprocess.run([cc, *flags, *options, "tests/test_app.c", "-lm", "-o", output_arg],
                       cwd=ROOT, check=True)
        p = subprocess.run([str(exe)], cwd=tmp, stdout=subprocess.PIPE)
        output = p.stdout.decode("utf-8", "replace").replace("\r\n", "\n")
        print(output, end="", flush=True)
        p.check_returncode()
        for prefix in CASES:
            require("PASS "+prefix in output, f"missing case {prefix}")
        for sign in "+-":
            for angle in (90, 180, 360):
                require(f"PASS lever {sign}{angle} deg" in output, "missing lever test")
        stable = [x for x in output.splitlines() if not x.startswith("PASS host ZERO mean")]
        require(prev is None or stable == prev, "instrumented result mismatch")
        prev = stable


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    cli.add_argument("--temp-root", type=Path, default=None)
    cli.add_argument("--no-ubsan", action="store_true", help="single pass for older GCC versions")
    cli.add_argument("--m3", action="store_true", help="require fresh AXF replay and exact JSON match")
    args = cli.parse_args()
    parent = (args.temp_root or Path(tempfile.gettempdir())).resolve()
    tmp = parent / ("ops-v3-" + uuid.uuid4().hex)
    tmp.mkdir(parents=True, mode=0o755)
    try:
        regression(args, tmp)
    finally:
        if tmp.resolve().parent == parent:
            (tmp/"ops_tests.exe").unlink(missing_ok=True)
            tmp.rmdir()
    check_m3_data()
    sys.stdout.flush()
    if args.m3 or all(importlib.util.find_spec(m) for m in ("capstone", "elftools", "unicorn")):
        subprocess.run([sys.executable, "-B", str(ROOT/"tests/trace_m3.py"),
                        "--compare", str(ROOT/"validation/m3.json")], check=True)
    else:
        print("M3: recorded AXF-bound estimates checked. Live replay needs tests/requirements-m3.txt.")
    print("PASS GCC and Cortex-M3 budgets (offline)")


if __name__ == "__main__":
    main()
