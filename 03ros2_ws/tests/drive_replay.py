"""Cross 2 layouts x 3 mount angles x 2 zones x 6 latencies x 4 gains x 3 drifts."""

from __future__ import annotations

import ctypes as C
import csv
import itertools
import os
from functools import lru_cache
from pathlib import Path
import numpy as np

from r1_base.protocol import bundle, Frame
from r1_mission.toppra import plan
from r1_mission.spline import stops
from r1_mission.field_sdf import FieldSDF
from r1_mission.field_layout import default_layout
from r1_mission.transform import Transform

COLUMNS = "seconds clearance xy yaw cbf relaxed ticks state error bad progress slip estimated false_stops".split()


@lru_cache(None)
def track(layout, zone, scale):
    d = default_layout()
    if layout == "layer92":
        d["docks"].update(rough_x_mm=316, storage_y_mm=2084)
    field = FieldSDF(d)
    return field, plan(field, zone, scale)


def encode(legs, tf):
    wires = []
    seq = 65530
    for token, leg in enumerate(legs, 1):
        parts = bundle(
            token, 35000, tf.wire(), [p.payload() for p in leg.segments], flags=leg.flags
        )
        data = bytearray()
        for key, payload in parts:
            data.extend(Frame(key, seq, payload).encode())
            seq = (seq + 1) & 65535
        wires.append(bytes(data))
    return b"".join(wires), np.asarray([len(b) for b in wires], dtype=np.int32)


@lru_cache(None)
def circuit(layout, zone, scale, alpha):
    field, legs = track(layout, zone, scale)
    tf = Transform.at_start(stops(field.layout, zone)[0], alpha)
    return field, *encode(legs, tf)


def rig():
    lib = C.CDLL(str(Path(os.environ["RK_RIG_LIB"]).resolve()))
    i, d, p = C.c_int, C.c_double, C.c_void_p
    lib.replay.argtypes = [C.c_char_p, p, i, p, i, i, d, d, i, p, p, i]
    lib.replay.restype = i
    return lib


def execute(lib, circuit, lag, eff, drift, slip=False, want_trace=False):
    field, data, sizes = circuit
    reports = np.zeros((len(sizes), len(COLUMNS)))
    trace = np.full((16000 if want_trace else 0, 11), np.nan)
    rc = lib.replay(
        data,
        sizes.ctypes.data,
        len(sizes),
        field.args[0],
        field.args[1],
        lag,
        eff / 100,
        drift * 0.001,
        int(slip),
        reports.ctypes.data,
        trace.ctypes.data,
        len(trace),
    )
    return rc, reports, trace[np.isfinite(trace[:, 0])]


SCALES = (1.0, 0.95, 0.85, 0.75, 0.50)


def run(folder, scales=SCALES, workers=4):
    from concurrent.futures import ThreadPoolExecutor

    device = rig()
    root = Path(folder)
    root.mkdir(parents=True, exist_ok=True)
    summaries = {}
    axes = (
        ("default", "layer92"),
        (1, 2),
        (0.0, 2.46, 2.50),
        (20, 30, 40, 50, 60, 65),
        (93, 94, 95, 96),
        (-35, 0, 35),
    )
    cases = list(itertools.product(*axes))
    assert len(cases) == 864
    with (root / "circuits.csv").open("w", newline="", encoding="utf8") as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "scale",
                "layout",
                "zone",
                "mount_deg",
                "delay_ms",
                "eff_pct",
                "drift_mrad_s",
                "rc",
                "seconds",
                "gap_bound_mm",
                "estimated_gap_mm",
                "false_stops",
                "max_xy_mm",
                "max_yaw_deg",
                "cbf_ticks",
                "relaxed_ticks",
                "ticks",
                "slip_ticks",
                *[f"leg{i + 1}_s" for i in range(8)],
            ]
        )
        for scale in scales:
            for layout, z, angle in itertools.product(*axes[:3]):
                circuit(layout, z, scale, angle)

            def play(args):
                layout, z, alpha, lag, eff, drift = args
                rc, rows, _ = execute(device, circuit(layout, z, scale, alpha), lag, eff, drift)
                return rc, rows

            with ThreadPoolExecutor(workers) as pool:
                results = list(pool.map(play, cases))
            for key, (rc, v) in zip(cases, results):
                writer.writerow(
                    [
                        scale,
                        *key,
                        rc,
                        round(sum(v[:, 0]), 4),
                        *np.round(
                            [
                                min(v[:, 1]),
                                min(v[:, 12]),
                                sum(v[:, 13]),
                                max(v[:, 2]),
                                max(v[:, 3]),
                            ],
                            7,
                        ),
                        *map(int, v[:, [4, 5, 6, 11]].sum(axis=0)),
                        *np.round(v[:, 0], 4),
                    ]
                )
                assert not rc, (scale, key, rc, v.tolist())
                assert all(v[:, 7] == 4) and not v[:, 8].any() and not v[:, 9].any()
                assert min(v[:, 1]) > 0 and min(v[:, 12]) > 0 and v[:, 13].sum() == 0
            v = np.stack([rows for _, rows in results])
            total = v[:, :, 0].sum(axis=1)
            summaries[str(scale)] = dict(
                circuits=len(v),
                arrivals=int(v.shape[0] * v.shape[1]),
                collisions=int((v[:, :, 1] <= 0).sum()),
                false_stops=int(v[:, :, 13].sum()),
                min_gap_bound_mm=float(v[:, :, 1].min()),
                min_estimated_mm=float(v[:, :, 12].min()),
                peak_error_mm=float(v[:, :, 2].max()),
                peak_error_deg=float(v[:, :, 3].max()),
                cbf_ticks=int(v[:, :, 4].sum()),
                relaxed_ticks=int(v[:, :, 5].sum()),
                ticks=int(v[:, :, 6].sum()),
                median_s=float(np.median(total)),
                max_s=float(max(total)),
            )
            if scale == 1.0:
                for zone in (1, 2):
                    rc, _, trace = execute(
                        device, circuit("default", zone, scale, 2.46), 65, 93, 35, want_trace=True
                    )
                    assert not rc
                    np.savetxt(
                        root / f"path-{zone}.csv",
                        trace,
                        delimiter=",",
                        header="leg,t_ms,seg,x_mm,y_mm,yaw_rad,cte_mm,cbf_h_mm,cbf,elapsed_s,gap_mm",
                        comments="",
                        fmt="%.8g",
                    )
    return summaries
