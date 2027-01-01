"""Replay projected centres at controlled SOE timestamps against the real EKF.

All coordinates are synthetic. The estimator can veto a pick or lead a
hover. The independent stillness detector and motion veto are still required.
"""

import cmath
import csv
from itertools import product
import math
import random

NOISE = (0.0, 0.04, 0.08, 0.12, 0.18, 0.25, 0.35, 0.55)
INTEGER = (
    "case",
    "slots",
    "sector",
    "rejected",
    "fps",
    "sign",
    "skip19",
    "frames",
    "stale",
    "scored",
    "confirmed",
    "with_estimate",
    "late",
    "late_confirmed",
    "late_no_clock",
    "late_wrong",
    "under_320",
    "misclassified",
)
CHANGES = dict(reverse=4, changed=8, gap=12, hidden=4, single=4, stopped=4)


def configurations():
    core = product((30, 60), (0.55, 0.8), (0.8, 1.8, 3.75), NOISE, (-1, 1), (False, True))
    for index, (fps, spin, dwell, noise, sign, drop) in enumerate(core):
        yield index, fps, spin, dwell, noise, sign, drop, 0.09 if drop else 0.0, 215.0, 3, 120
    # Fixed control distribution and a distinct held-out sequence.
    for seed, offset in ((38455, 10000), (100014, 20000)):
        generator = random.Random(seed)
        choose = generator.choice
        interval = generator.uniform
        for index in range(offset, offset + 512):
            yield (
                index,
                choose((30, 50, 60)),
                interval(0.38, 0.93),
                interval(0.65, 4.0),
                choose((0.12, 0.25, 0.35, 0.55)),
                choose((-1, 1)),
                choose((False, True)),
                interval(0.005, 0.15),
                choose((125.0, 200.0, 320.0, 530.0)),
                choose((2, 3)),
                120 if offset == 10000 else choose((60, 90, 120, 150)),
            )


def simulate(index, fps, turn, dwell, sigma, sign, dropped, jitter, radius, slots, sector):
    from r1_vision.kalman_2d import PolarEKF

    step = math.radians(sector) * sign
    rng = random.Random(31020 + index)
    tracker = PolarEKF((0.0, 0.0), radius)
    full = dwell + turn
    reads = stale = scored = rejected = 0
    late = confirmed = late_confirmed = 0
    learned = strongly_late = unknown = 0
    peakd = peaka = peakrem = excess = 0.0
    near = misses = 0
    # The first three cycles give the estimator a chance to learn two
    # complete intervals. Only the fourth and fifth plateaus are scored.
    ticks = math.ceil(5 * full * fps)
    for i in range(ticks):
        if dropped and i % 19 == 10:
            continue
        t = (i + (rng.uniform(-jitter, jitter) if i else 0)) / fps
        cycle = math.floor(t / full)
        phase = t - cycle * full
        u = min(1.0, phase / turn)
        ang = step * (cycle + u * u * (3.0 - 2 * u))
        centers = {}
        for k in (1, 5, 6)[-slots:]:
            point = cmath.rect(radius, ang + k * math.tau / 3.0)
            centers[k] = (point.real + rng.gauss(0.0, sigma), point.imag + rng.gauss(0.0, sigma))
        if not tracker.update(t, centers):
            # Some fast, irregular inputs exceed the angular innovation gate.
            assert not tracker.confirmed(6) and tracker.remaining(t) is None
            rejected += 1
        reads += 1
        if i % 61 == 5:
            assert not tracker.update(t, centers)
            stale += 1
        if cycle >= 3 and turn + 0.16 <= phase < full:
            remaining = tracker.remaining(t)
            vote = tracker.confirmed(6)
            confirmed += int(vote)
            scored += 1
            if remaining is not None:
                learned += 1
                if vote and full - phase < 0.320:
                    near += 1
                excess = max(excess, remaining - (full - phase))
                if vote and full - phase < 0.320 and remaining >= 0.320:
                    misses += 1
                peakrem = max(peakrem, abs(remaining - (full - phase)))
                peakd = max(peakd, abs(tracker.dwell_s - dwell))
                peaka = max(peaka, abs(tracker.step_rad - step))
            if full - phase <= 0.22:
                late += 1
                if vote:
                    late_confirmed += 1
                    if remaining is None:
                        unknown += 1
                    elif remaining >= 0.32:
                        strongly_late += 1
    # Data after a blind interval cannot inherit a grab authorisation.
    assert tracker.update(t + 0.35, centers) and not tracker.confirmed(6)
    assert tracker.remaining(tracker.time) is None
    return dict(
        case=index,
        radius=radius,
        slots=slots,
        sector=sector,
        rejected=rejected,
        fps=fps,
        spin_s=turn,
        still_s=dwell,
        px=sigma,
        sign=sign,
        skip19=int(dropped),
        jitter=jitter,
        frames=reads,
        stale=stale,
        scored=scored,
        confirmed=confirmed,
        with_estimate=learned,
        late=late,
        late_confirmed=late_confirmed,
        late_no_clock=unknown,
        late_wrong=strongly_late,
        under_320=near,
        misclassified=misses,
        overestimate_s=excess,
        peak_dwell_s=peakd,
        peak_step_rad=peaka,
        peak_remaining_s=peakrem,
    )


def summarize(records):
    out = {}
    for noise in sorted(set(row["px"] for row in records)):
        t = [r for r in records if r["px"] == noise]
        row = {"cases": len(t), "seen": sum(r["with_estimate"] > 0 for r in t)}
        for k in (
            "frames",
            "rejected",
            "stale",
            "scored",
            "confirmed",
            "with_estimate",
            "late",
            "late_confirmed",
            "late_no_clock",
            "late_wrong",
            "under_320",
            "misclassified",
        ):
            row[k] = sum(r[k] for r in t)
        for k in ("peak_dwell_s", "peak_step_rad", "peak_remaining_s", "overestimate_s"):
            row[k] = max(r[k] for r in t)
        out[str(noise)] = row
    return out


def step_changes(klass):
    """Distinguish mid-plateau uncertainty from a stable, indexed rhythm."""
    counted = dict(reverse=0, changed=0, gap=0, hidden=0, single=0, stopped=0)
    for fps, sign in product((30, 60), (-1, 1)):
        radius, step = 215.0, sign * math.tau / 3

        def emit(e, t, theta, visible=(1, 5, 6)):
            values = {k: cmath.rect(radius, theta + k * math.tau / 3) for k in visible}
            assert e.update(t, {k: (p.real, p.imag) for k, p in values.items()})

        def visit(steps, rests, hidden=False):
            e = klass((0.0, 0.0), radius)
            elapsed = 0
            phase = 0.0
            reports = []
            for cycle, dtheta in enumerate(steps):
                spin = int(0.6 * fps)
                rest = round(fps * rests[cycle])
                for i in range(spin + rest):
                    u = min(i / spin, 1.0)
                    angle = phase + dtheta * u * u * (3 - 2 * u)
                    available = (1,) if hidden and spin // 3 < i < spin else (1, 5, 6)
                    emit(e, (elapsed + i) / fps, angle, available)
                reports.append((e.dwell_s, e.step_rad, e.remaining(e.time)))
                phase += dtheta
                elapsed += spin + rest
            return reports, e, elapsed, phase

        shifts = [step] * 4 + [-step] * 3
        r, _, _, _ = visit(shifts, [1.8] * 7)
        assert abs(r[3][0] - 1.8) < 0.03 and abs(r[3][1] - step) < 1e-6
        assert r[4] == r[5] == (None, None, None), r
        assert abs(r[6][0] - 1.8) < 0.03 and abs(r[6][1] + step) < 1e-6
        counted["reverse"] += 1
        for new in (0.9, 2.8):
            r, _, _, _ = visit([step] * 7, [1.8] * 3 + [new] * 4)
            assert r[4] == (None, None, None)
            assert abs(r[5][0] - new) < 0.03 and abs(r[6][0] - new) < 0.03
            counted["changed"] += 1
        r, e, _, _ = visit([step] * 6, [1.8] * 6, hidden=True)
        assert not e.cadence.samples and all(d[2] is None for d in r)
        counted["hidden"] += 1
        for gap in (0.11, 0.26, 0.8):
            _, e, elapsed, phase = visit([step] * 4, [1.8] * 4)
            assert e.dwell_s is not None
            expected = tuple(e.cadence.samples)
            for i in range(fps):
                emit(e, (elapsed + i) / fps + gap, phase)
                assert e.remaining(e.time) is None and tuple(e.cadence.samples) == expected
            counted["gap"] += 1
        for observed in ((1,), (1, 5, 6)):
            e = klass((0.0, 0.0), radius)
            for i in range(6 * fps):
                motion = step * (i / fps) if len(observed) == 1 else sign * 0.002 * math.sin(i)
                emit(e, i / fps, motion, observed)
            assert not e.cadence.samples and e.remaining(e.time) is None
            counted["single" if len(observed) == 1 else "stopped"] += 1
    return counted


def review(path):
    def require(ok):
        if not ok:
            raise ValueError("节拍噪声回放不一致")

    with path.open(encoding="utf-8", newline="") as f:
        rows = [
            {k: (int if k in INTEGER else float)(v) for k, v in row.items()}
            for row in csv.DictReader(f)
        ]
    require(len(rows) == 384 + 2 * 512)
    for row, config in zip(rows, configurations()):
        index, fps, turn, dwell, sigma, sign, dropped, jitter, radius, slots, sector = config
        require(
            tuple(
                row[k]
                for k in (
                    "case",
                    "fps",
                    "spin_s",
                    "still_s",
                    "px",
                    "sign",
                    "skip19",
                    "jitter",
                    "radius",
                    "slots",
                    "sector",
                )
            )
            == config
        )
        frames = range(math.ceil(5 * (turn + dwell) * fps))

        def present(j):
            return not dropped or j % 19 != 10

        require(row["frames"] == sum(present(j) for j in frames))
        require(row["stale"] == sum(present(j) for j in frames if j % 61 == 5))
        require(0 <= row["rejected"] <= row["frames"])
        require(0 <= row["with_estimate"] <= row["scored"] <= row["frames"])
        require(0 <= row["late_confirmed"] <= row["confirmed"] <= row["scored"])
        require(0 <= row["late_no_clock"] <= row["late_confirmed"] <= row["late"] <= row["scored"])
        require(0 <= row["under_320"] <= min(row["confirmed"], row["with_estimate"]))
        require(row["late_wrong"] == row["misclassified"] == 0)
        require(
            all(
                math.isfinite(v) and v >= 0
                for k, v in row.items()
                if k.startswith(("peak_", "overestimate_"))
            )
        )
        if index < 384:
            require(row["late_no_clock"] == row["rejected"] == 0)
            require(
                row["peak_dwell_s"] < 0.1
                and row["peak_step_rad"] < 0.01
                and row["peak_remaining_s"] < 0.15
                and row["overestimate_s"] <= 0.02
            )
    groups = summarize(rows[:384])
    require(all(g["late_confirmed"] > 0 and g["seen"] == g["cases"] == 48 for g in groups.values()))
    stress = {
        name: summarize(rows[pos : pos + 512]) for name, pos in (("control", 384), ("varied", 896))
    }
    for values in stress.values():
        require(sum(x["under_320"] for x in values.values()) > 0)
    return dict(cases=384, groups=groups, stress=stress)


def run(folder):
    from r1_vision.kalman_2d import PolarEKF

    changes = step_changes(PolarEKF)
    assert changes == CHANGES
    csvfile = folder / "cadence.csv"
    with csvfile.open("w", encoding="utf8", newline="") as f:
        for i, k in enumerate(configurations()):
            d = simulate(*k)
            if not i:
                writer = csv.DictWriter(f, fieldnames=d.keys())
                writer.writeheader()
            writer.writerow(d)
    return dict(changes=changes, **review(csvfile))
