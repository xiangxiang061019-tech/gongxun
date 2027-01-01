"""Audit nominal R/Z time contributions against the recorded competition.

Each contact and view is a knot. Count a full *reference* R S-curve
between knots, at maximum controller caps and a zero-length extension
for the shaper. Charge only a rest-to-gate or gate-to-rest time for Z
outside the overlap region. Give X, servo, camera, setup and IO zero time.
This is a conditional calculation for these knots, NOT a lower bound for
V6.2 wall time. In particular FD can take over before the last reference
sample, and real short Z drops have a separate acceleration law.
"""

from __future__ import annotations

import csv
import gzip
from hashlib import sha256
from itertools import groupby
import json
from math import sqrt
from pathlib import Path
from statistics import median, mean

HERE = Path(__file__).resolve().parents[1] / "validation/comparison"
VALIDATION = HERE.parent
GATE = 75.0
VIEW, TRAVEL, TRAY = (90.0, 140.0), (90.0, 134.0), (198.0, 109.0)


def rotation(angle, loaded, extension=0.0):
    """Match arm_stream.h, arm_shaper.h and arm_scurve.c for this fixture."""
    d = abs(angle)
    if d == 0:
        return 0.0, 0.0
    a = 850.0 if loaded else 1200.0
    speed = 420.0 if loaded else 520.0
    ramp = min(0.090, max(0.030, 0.22 * sqrt(d / a)))
    budget = 0.98 * a
    # All nonzero nominal moves here have an acceleration plateau and
    # no velocity plateau, so b solves b(b+u)=d/A directly.
    b = 0.5 * (sqrt(ramp * ramp + 4 * d / budget) - ramp)
    assert b >= ramp and b * budget <= speed
    hz = 3.0 / sqrt(1.0 + 0.35 * min(extension / 120.0, 1.5) ** 2 + 0.22 * int(loaded))
    tail = (0.5 + int(loaded) * 0.5) / (hz * sqrt(1.0 - 0.08**2))
    return 2 * (ramp + b), tail


def csv_rows(file):
    with (gzip.open if file.suffix == ".gz" else open)(
        file, "rt", encoding="utf-8", newline=""
    ) as stream:
        yield from csv.DictReader(stream)


def stats(seq):
    items = list(seq)
    return {
        k: round(fn(items), 9)
        for k, fn in (("min", min), ("median", median), ("mean", mean), ("max", max))
    }


def account(contacts):
    # All views and folding points are charged once. Include neither
    # X extension nor the extra 6 mm of travel-to-view lift at fixed stations.
    r_empty = r_full = shaper = z_extra = 0.0
    loaded = False
    origin = TRAVEL
    rotations = 0
    low_moves = 0

    def segment(target):
        nonlocal origin, r_empty, r_full, shaper, z_extra, rotations, low_moves
        d = abs(target[0] - origin[0])
        base, tail = rotation(d, loaded)
        if loaded:
            r_full += base
        else:
            r_empty += base
        shaper += tail
        rotations += int(bool(d))
        # A rest-to-rest stroke at acceleration <= A needs 2 sqrt(d/A).
        # Before the first crossing of the gate, or after the last, only one
        # endpoint is at rest, so charge sqrt(2*d/A) for that part.
        direct = 2 * sqrt(abs(origin[1] - target[1]) / 1500.0)
        extra = 0.0
        if d:
            for _, z in (origin, target):
                extra += sqrt(2 * max(0.0, GATE - z) / 1500.0)
                low_moves += int(z < GATE)
        z_extra += max(extra, direct - base - tail)
        origin = target

    assert len(contacts) == 48
    for j, c in enumerate(contacts, 1):
        assert int(c["contact"]) == j
        local = (j - 1) % 24 + 1
        if local in (1, 7, 19):
            assert not loaded
            origin = TRAVEL if local == 1 else VIEW
        if local == 13:
            assert not loaded
            segment(VIEW)
        site = c["site"]
        if site == "raw":
            target = 90.0, 40.0
        elif site == "tray":
            target = TRAY
        else:
            assert site in ("rough", "storage")
            # Ground ring K1 is the positive R side in world32.
            target = 90.0 + (2 - int(c["ring"])) * 36.87, (66.0 if j > 42 else 6.0)
        assert abs(float(c["z_mm"]) - target[1]) < 0.36
        assert abs(float(c["r_deg"]) - target[0]) < 1.5
        assert bool(int(c["closing"])) != loaded
        segment(target)
        loaded = not loaded
        if local in (6, 18, 24):
            assert not loaded
            segment(TRAVEL)
    return dict(
        r_loaded_base_s=r_full,
        r_empty_base_s=r_empty,
        shaper_s=shaper,
        z_extra_s=z_extra,
        total_s=r_full + r_empty + shaper + z_extra,
        r_motions=rotations,
        low_crossings=low_moves,
    )


def review(root=VALIDATION):
    rotations = root / "budget32/rotations.csv"
    log = root / "world32/contacts.csv.gz"
    ledger = root / "world32/matches.csv"
    reference = list(csv_rows(rotations))
    errors = []
    for c in reference:
        base, tail = rotation(
            float(c["end_deg"]) - float(c["start_deg"]), bool(int(c["load"])), float(c["x_mm"])
        )
        errors.extend([abs(float(c["base_s"]) - base), abs(float(c["shaped_s"]) - base - tail)])
    assert len(errors) == 28 and max(errors) < 2e-6
    runs = list(csv_rows(ledger))
    estimates = []
    for n, (seed, g) in enumerate(groupby(csv_rows(log), key=lambda q: q["seed"])):
        assert n == int(seed) == int(runs[n]["seed"])
        est = account(list(g))
        assert est["total_s"] < float(runs[n]["axes_s"])
        estimates.append(est)
    assert len(estimates) == len(runs) == 1296

    def col(k):
        return stats(r[k] for r in estimates)

    zero_wait = [float(r["total_s"]) - float(r["wait_s"]) - float(r["other_s"]) for r in runs]
    stop_only = [x - float(r["drive_s"]) for x, r in zip(zero_wait, runs)]
    assert all(
        abs(q + float(r["overlap_s"]) - float(r["grip_s"]) - float(r["axes_s"])) < 2e-6
        for q, r in zip(stop_only, runs)
    )
    return dict(
        model="conditional full nominal R references, nominal R gate and 1500 mm/s^2 Z; "
        "not wall-time bounds. No X, tray claim, visual or IO cost.",
        hardware=False,
        sources={
            q.relative_to(root).as_posix(): sha256(q.read_bytes()).hexdigest()
            for q in (rotations, log, ledger)
        },
        compared_to_c=len(reference),
        max_error_s=max(errors),
        tasks=len(runs),
        nominal={k: col(k) for k in estimates[0]},
        recorded_axes_s=stats(float(r["axes_s"]) for r in runs),
        hypothetical_free_wait_and_other_s=stats(zero_wait),
        hypothetical_free_wait_and_other_drive_24_s=stats(q + 24 for q in stop_only),
        hypothetical_free_wait_and_other_drive_27_5_s=stats(q + 27.5 for q in stop_only),
        same_wait_and_other_drive_24_s=stats(
            float(r["total_s"]) - float(r["drive_s"]) + 24 for r in runs
        ),
    )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Assertions required")
    result = review()
    if result != json.loads((HERE / "axis_budget.json").read_bytes()):
        raise SystemExit("Axis reference mismatch")
    print("PASS nominal R/Z calculation", result["nominal"]["total_s"])
