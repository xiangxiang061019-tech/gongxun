"""Paired sensitivity experiment at the V6 receiver limits. No profile is saved to a robot."""

from pathlib import Path
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from itertools import product
import json
import math
import sys
from unittest.mock import patch

LIMITS = {
    "released": (1.486, 0.9516 / (280.0 * math.tau * 0.0375 / 60.0), 0.644, 3.18),
    "near": (1.496, 0.869, 0.648, 3.19),
    "edge": (1.499, 0.8699, 0.6499, 3.199),
}


def run(work):
    import numpy as np
    import r1_mission.toppra as t
    import match_replay as match
    import drive_replay as drive
    from geometry_checks import rim

    original = t._mesh
    from grid32 import device as witness_device

    device = witness_device()
    axes = ((1, 2), (20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35))
    pairs = list(product(*axes))

    def trial(row):
        z, lag, eff, drift = row
        plan, link = match.floor(z)
        rc, h, _ = drive.execute(device, link, lag, eff, drift)
        # Read the thread-local continuous sweep from this worker, including
        # the ordinary-zone bound and each nonterminal join. Keep EKF point
        # estimates separate from simulated true-body clearance.
        witness = np.zeros((8, 5))
        device.replay_witness(witness.ctypes.data, 8)
        assert not rc and len(h) == 8 and np.all(h[:, 7] == 4) and not h[:, [8, 9, 13]].any(), (
            row,
            rc,
        )
        assert np.isfinite(witness).all() and np.isfinite(h).all()
        assert np.all(witness[:, 2] == [len(leg.segments) - 1 for leg in plan.legs])
        assert (
            min(h[:, 1]) >= 5.0 - 1.0e-8 and min(witness[:, 0]) >= 8.0 and min(witness[:, 1]) > 0.01
        )
        assert h[:, 2].max() <= 3.0 and h[:, 3].max() <= 0.25
        return (
            row
            + tuple(h[:, 0])
            + (h[:, 0].sum(), h[:, 1].min(), h[:, 12].min(), int(sum(h[:, 13])), int(sum(h[:, 5])))
            + (witness[:, 0].min(), witness[:, 1].min(), h[:, 2].max(), h[:, 3].max())
        )

    def measured(name, coeff):
        # Rebuild the velocity bounds from geometry. Reuse the real jerk projector,
        # trajectory serializer and C peer. Never increase the narrow turn factor.
        acc, wheel, lateral, angular = coeff

        # Initial cells go directly through _mesh after full-curve certification.
        # Subdivision goes via _span and then into _mesh. Cover BOTH branches.
        inspected = set()

        def fingerprint(c):
            return tuple(c.vector())

        def limits(field, c, scale):
            p = original(field, c, scale)
            if p is None:
                return p
            inspected.add(fingerprint(c))
            u = np.linspace(0.0, 1.0, len(p.ds) + 1)
            _, g, _, k, h = t.jets(c, u)
            v = wheel * t.WHEEL_V
            maximum = max(1.0, np.max(np.abs(g)))
            # The continuous-join mesh uses the full yaw jet and the
            # conservative unsigned slope computed for the MCU envelope.
            shape = np.minimum.reduce(
                (
                    v / np.max(np.abs(g), axis=1),
                    angular / np.maximum(0.001, np.abs(h)),
                    np.sqrt(lateral / np.maximum(0.001, np.abs(k))),
                )
            )
            fraction = np.clip((p.gap - 5.0) / 7.0, 0.0, 1.0)
            clearance = 0.255 + 0.745 * fraction**2 * (3.0 - 2.0 * fraction)
            limit = float(
                min(
                    min(shape) * scale,
                    clearance * scale,
                    c.ceiling * scale,
                    math.sqrt(1.894 / max(0.01, p.mesh[4])),
                    math.sqrt(7.31 / max(0.01, p.mesh[6])),
                )
            )
            cap = np.minimum(shape * scale, limit)
            if name == "released":
                assert abs(p.limit - limit) < 1.0e-9 and abs(p.acc - acc / maximum) < 1.0e-9
                assert np.max(np.abs(p.cap - cap)) < 1.0e-9
                return p
            p.acc, p.cap, p.limit = acc / maximum, cap, limit
            p.mesh[1:3] = p.acc, p.limit
            return p

        lengths = []
        peaks = []
        match.floor.cache_clear()
        with patch.object(t, "_mesh", limits):
            for zone in (1, 2):
                route, _ = match.floor(zone)
                lengths.append(sum(leg.seconds for leg in route.legs))
                for leg in route.legs:
                    for segment in leg.segments:
                        assert fingerprint(segment.curve) in inspected
                        peaks.append(rim(segment))
        # The cached wire image is fixed before any worker starts.
        with ThreadPoolExecutor(3) as pool:
            rows = list(pool.map(trial, pairs))
        names = [
            "zone",
            "delay_ms",
            "eff_pct",
            "drift_mrad_s",
            *(leg.stage for leg in route.legs),
            "duration_s",
            "gap_mm",
            "ekf_gap_mm",
            "false_stops",
            "relaxed",
            "outside_mm",
            "join_mps",
            "peak_xy_mm",
            "peak_yaw_deg",
        ]
        with (work / (name + ".csv")).open("w", newline="", encoding="utf8") as f:
            w = csv.writer(f)
            w.writerow(names)
            w.writerows(rows)
        a = np.array(rows)
        peak = np.max(peaks, 0)[:2]
        assert peak[0] <= 280 and peak[1] <= 540 and len(rows) == 144 and not a[:, 15:17].any()
        result = dict(
            coefficients=coeff,
            segments=len(peaks),
            checked_meshes=len(inspected),
            wheel_peak=peak.tolist(),
            eta=lengths,
            duration=np.percentile(a[:, 12], [0, 50, 100]).tolist(),
            min_gap=np.min(a[:, 13:15], 0).tolist(),
            false_or_relaxed=np.sum(a[:, 15:17], 0).tolist(),
            outside_mm=a[:, 17].min(),
            join_mps=a[:, 18].min(),
            peak_xy_mm=a[:, 19].max(),
            peak_yaw_deg=a[:, 20].max(),
        )
        return result, a[:, 12]

    cases = {}
    baseline = None
    for name, coeff in LIMITS.items():
        item, v = measured(name, coeff)
        if baseline is None:
            baseline = v
        item["time_delta_s"] = np.percentile(v - baseline, [0, 50, 100]).tolist()
        cases[name] = item
        print(name, item["duration"], item["time_delta_s"], flush=True)
    match.floor.cache_clear()
    return cases


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
    from native import ROOT, compile_to
    from qualify import source_hash, paths

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    work = parser.parse_args().output.resolve()
    if not __debug__ or work.exists() or work.is_relative_to(ROOT):
        parser.error("开启断言并指定发布树外的新目录")
    work.mkdir(parents=True)
    paths(work)
    compile_to(work / "lib", ("field", "rig", "vision"))
    result = dict(
        source_sha256=source_hash(), hardware=False, pairs=144, raw_x_mm=2135, profiles=run(work)
    )
    (work / "result.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8"
    )


if __name__ == "__main__":
    main()
