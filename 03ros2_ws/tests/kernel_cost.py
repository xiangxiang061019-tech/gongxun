"""Host diagnostics only. Keep the original end-to-end wall clock gates unchanged."""

import argparse
import csv
import ctypes as C
import json
import os
from pathlib import Path
import platform
import sys


def run(work):
    import numpy as np
    from indexed_sensor import fixture, IDS
    from onset_replay import camera, decode, Optics, TopMotion
    from r1_vision.top_motion import _narrow, _NPTR
    from r1_mission.field_layout import default_layout
    from r1_mission.field_sdf import FieldSDF

    timer = C.CDLL(os.environ["RK_COST_LIB"])
    ptr = C.c_void_p
    timer.cost_frequency.restype = C.c_uint64
    timer.cost_narrow.argtypes = [ptr] * 5 + [C.c_int, ptr, ptr, ptr]
    timer.cost_sdf.argtypes = [ptr, ptr, C.c_int, C.c_double, ptr, C.c_int, ptr, ptr]
    freq = timer.cost_frequency()
    assert freq > 0

    def stats(name, records, limit):
        ns = np.array([int(t) * 1_000_000_000 / freq for _, _, t in records])
        with (work / (name + ".csv")).open("w", newline="", encoding="utf8") as f:
            writer = csv.writer(f)
            writer.writerow(("color", "sample", "ticks", "ns"))
            writer.writerows((*r, v) for r, v in zip(records, ns))
        return dict(
            calls=len(records),
            min_us=float(ns.min() / 1000),
            median_us=float(np.median(ns) / 1000),
            p99_us=float(np.percentile(ns, 99) / 1000),
            max_us=float(ns.max() / 1000),
            threshold_us=limit,
            at_or_above=int((ns >= limit * 1000).sum()),
        )

    layout = default_layout()
    layout["obstacles"] = [
        dict(id="disk", shape="circle", x_mm=1202, y_mm=884, diameter_mm=62),
        dict(id="plate", shape="rect", x_mm=1516, y_mm=2044, width_mm=60, height_mm=113),
    ]
    field = FieldSDF(layout)
    with (Path(__file__).resolve().parents[1] / "validation/geometry/sdf-timing.csv").open(
        newline=""
    ) as fp:
        poses = np.array(
            [[float(r[k]) for k in ("x_mm", "y_mm", "yaw_rad")] for r in csv.DictReader(fp)], dtype="d"
        )
    ref = [field.sample(*pt) for pt in poses]
    result = np.zeros((8000, 5), dtype="d")
    clock = np.zeros(8000, dtype=np.uint64)
    assert poses.shape == (8000, 3) and poses.flags.c_contiguous and np.isfinite(poses).all()
    assert (
        timer.cost_sdf(
            field.native.r1_sdf,
            *field.args,
            poses.ctypes.data,
            len(poses),
            result.ctypes.data,
            clock.ctypes.data,
        )
        == 0
    )
    assert all(
        tuple(v[:4]) == row[:4] and field.labels[int(v[4])] == row[4] for v, row in zip(result, ref)
    )
    sdf = stats("sdf", [(0, i, t) for i, t in enumerate(clock)], 100)

    records = []
    for cid in IDS:
        sensor = fixture(37, cid, 1, 40.0)
        bgr = decode(sensor.jpeg(0, 58.0), np.empty((720, 1280, 3), np.uint8))
        assert bgr.flags.c_contiguous and bgr.shape == (720, 1280, 3)
        start = camera(sensor, 40.0)
        lens = Optics(
            [[710, 0, sensor.u], [0, 710, sensor.v], [0, 0, 1]],
            [-0.02, 0.02, 0.0, 0.0, 0.0],
            size=(1280, 720),
        )
        tracker = TopMotion(
            lens, complex(sensor.u, sensor.v), complex(*start.p), start.radius, 1 + 0j, 60, 203.62
        )
        states = np.zeros((500, 8))
        expected = []
        for j in range(-20, 500):
            if j >= 0:
                states[j] = tracker.state[:]
            assert tracker.sample(bgr) is not None
            tracker.chord(bgr)
            if j >= 0:
                expected.append((tracker.support, *tracker.out))
        actual = np.zeros((500, 3))
        support = np.zeros(500, dtype=np.int32)
        clock = np.zeros(500, dtype=np.uint64)
        assert (
            timer.cost_narrow(
                _narrow,
                bgr.ctypes.data,
                _NPTR,
                tracker.model,
                states.ctypes.data,
                len(states),
                actual.ctypes.data,
                support.ctypes.data,
                clock.ctypes.data,
            )
            == 0
        )
        assert np.array_equal(np.column_stack([support, actual]), np.array(expected))
        records.extend((cid, i, t) for i, t in enumerate(clock))
    return dict(
        timer="QPC" if os.name == "nt" else "CLOCK_MONOTONIC_RAW",
        hz=freq,
        sdf=sdf,
        narrow=stats("narrow", records, 150),
        same_values=11000,
    )


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
    from native import ROOT, compile_to
    from qualify import source_hash, paths

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--jpeg-sdk", type=Path)
    cli.add_argument("--turbojpeg", type=Path)
    args = cli.parse_args()
    work = args.output.resolve()
    if not __debug__ or work.exists() or work.is_relative_to(ROOT):
        cli.error("开启断言并指定发布树外的新目录")
    if args.jpeg_sdk:
        os.environ["R1_TEST_JPEG_SDK"] = str(args.jpeg_sdk.resolve(strict=True))
    if args.turbojpeg:
        os.environ["R1_TEST_TURBOJPEG"] = str(args.turbojpeg.resolve(strict=True))
    work.mkdir(parents=True)
    paths(work)
    compile_to(work / "lib", ("field", "vision", "cost"))
    result = dict(
        source_sha256=source_hash(),
        hardware=False,
        os=platform.system(),
        machine=platform.machine(),
        **run(work),
    )
    (work / "result.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8"
    )
    print(result)


if __name__ == "__main__":
    main()
