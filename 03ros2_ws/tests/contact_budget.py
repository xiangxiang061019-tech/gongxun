"""Measured contact budgets for the competition fixture.

Keep the actual clock and counterfactuals separate. These minima describe
the recorded control policy, teaching and fixture only. They are NOT
physical lower bounds for arbitrary controllers or mechanical designs.
"""

from __future__ import annotations

import csv
from collections import defaultdict
from statistics import median

import match_replay as m

COLUMNS = "contact begin_ms last_arm_ms grip_ms done_ms axes_ms packets cmd axis flags index age_ms"
HOLD = 120
PERIOD = round(m.PERIOD * 1000)
SPIN = round(m.SPIN * 1000)


def extract(work, marks):
    """Cross-check the flight recorder against the emitted UART requests.

    Within each visit discard all work before the chassis is stationary,
    all folding after the last contact, and every wait interval. A post-arm
    grip must have its own approach and must begin with the requested pose.
    """
    base = work.start_ms
    settled = dict((stage, round(t * 1000)) for stage, t, *_ in work.stamps)
    axes = [
        (a // 1000000 - base, b // 1000000 - base) for kind, a, b in work.log[4] if kind == "axes"
    ]
    grips = [
        (a // 1000000 - base, b // 1000000 - base) for kind, a, b in work.log[4] if kind == "grip"
    ]
    commands = [
        (t - base, c)
        for t, name, c in work.link.requests
        if name == "ARM_CMD" and c["cmd"] in (1, 2) and t >= base
    ]
    jaw = [
        (t - base, c)
        for t, name, c in work.link.requests
        if name == "SERVO_CMD" and c["cmd"] == 1 and t >= base
    ]
    assert len(grips) == len(marks) == len(jaw) == 48
    result = []
    prev_end = 0
    for mark, (t, cmd), (start, done), (_, stage, *_) in zip(marks, jaw, grips, work.link.contacts):
        n, ts, site, color, slot, ring, z, x, r = mark
        assert t == start == round(ts * 1000) and done - t >= HOLD
        assert (n % 2 == 1) == (cmd["pos_or_closed"] == 1150)
        begin = max(settled[stage], prev_end)
        subset = [(a, b) for a, b in axes if a >= begin and b <= t]
        active = 0
        edge = begin
        for a, b in sorted(subset):
            active += max(0, b - max(edge, a))
            edge = max(edge, b)
        assert 0 < active <= t - begin
        steps = [(p, c) for p, c in commands if begin <= p < t]
        last, final = steps[-1]
        assert last >= begin and t - last <= active and any(a == last and b == t for a, b in subset)
        assert abs(final["z_final_cmm"] - 100 * z) <= 36
        if site == "tray":
            assert final["cmd"] == 2 and final["flags"] & 16 and final["tray_pos"] == m.SLOTS[slot]
        if site == "raw":
            assert final["flags"] & 8
            index, age = divmod(t - work.origin * 1000, PERIOD)
            index = int(index)
            assert m.COLORS[index % 3] == int(color) and SPIN <= age < PERIOD - HOLD
        else:
            index, age = 0, 0.0
        result.append(
            (
                n,
                begin,
                last,
                t,
                done,
                active,
                len(steps),
                final["cmd"],
                final["axis_or_param"],
                final["flags"],
                index,
                round(age, 6),
            )
        )
        prev_end = done
    return result


def group(j, marks):
    # The first tray pickup at a fixed site starts from the camera view.
    # A subsequent tray trip starts from the previous workpiece. For an
    # empty return from a tray to a ring, the destination determines R.
    slot = (j - 1) % 24
    tag = 0
    if marks[j - 1][2] in ("rough", "stack"):
        tag = marks[j - 1][5]
    elif 6 < slot < 24 and marks[j - 2][2] in ("rough", "stack"):
        tag = marks[j - 2][5]
    return j, tag


def relaxed(durations, colors):
    """Max-plus relaxation of the ordered near-pocket index windows.

    Let t_i be closure command time. For a distance of k indexes, the
    earliest possible t_j - t_i is k*P - (P-spin-hold). Impose this
    difference for all pairs even across the intervening unload. No
    additional constraint on phase, acceleration or initial readiness.
    """
    end = 0
    raw = []
    index = 0
    for i, dt in enumerate(durations):
        end += dt
        if i in (0, 2, 4):
            k = i // 2
            if k:
                index += (m.COLORS.index(int(colors[k])) - m.COLORS.index(int(colors[k - 1]))) % 3
            for n, t in raw:
                end = max(end, t + (index - n) * PERIOD - (PERIOD - SPIN - HOLD))
            raw.append((index, end))
        end += HOLD
    return end


def summarize(folder, timelines, stages):
    groups = defaultdict(list)
    for code, drive, marks, steps in timelines:
        for record in steps:
            groups[group(record[0], marks)].append(record[5])
    with (folder / "approach_groups.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("contact ring trials min_ms median_ms max_ms".split())
        for (j, ring), values in sorted(groups.items()):
            writer.writerow([j, ring, len(values), min(values), median(values), max(values)])
    fastest = {k: min(v) for k, v in groups.items()}
    keys = "approach_s free_drive24_s index_s windows_drive24_s windows_recorded_drive_s".split()
    results = []
    with (folder / "relaxation.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["seed", "code", *keys])
        for i, (code, drive, marks, steps) in enumerate(timelines):
            durations = [fastest[group(record[0], marks)] for record in steps]
            free = sum(durations) + 48 * HOLD
            limited = sum(
                relaxed(durations[b * 24 : b * 24 + 24], code.split("+")[2 * b]) for b in (0, 1)
            )
            assert limited >= free
            values = [
                round(x * 0.001, 6)
                for x in (
                    sum(durations),
                    free + 24000,
                    limited - free,
                    limited + 24000,
                    limited + round(drive * 1000),
                )
            ]
            writer.writerow([i, code, *values])
            results.append(values)

    def stats(x):
        return dict(min=min(x), median=median(x), max=max(x), mean=round(sum(x) / len(x), 6))

    return dict(
        model="fastest observed axis union per contact and ring, free setup/fold/wait, two free initial phases",
        phase=phase_budget(folder, timelines, stages, fastest),
        hold_ms=HOLD,
        spin_ms=SPIN,
        period_ms=PERIOD,
        groups=len(groups),
        matches=len(results),
        times={k: stats(q) for k, q in zip(keys, zip(*results))},
    )


def phase_budget(folder, timelines, stages, fastest):
    """Fixed drive and near pocket. Give each action its sampled minimum.

    Preserve the SOE turntable epoch relative to first RAW arrival. Grant
    instantaneous setup, folding, perception, communication and stop pickup.
    An oracle knows all windows. A second relaxation requires a rotation
    since each arrival, but grants that observation even for a partial spin.
    Both keep the 120 ms jaw hold. Slopes below 100% are sensitivity only.
    All arithmetic until export is in 1/300 ms, so the 36 initial phases
    and percentage scale factors have exact integer representations.
    """
    units = 300
    step = PERIOD * units
    windows = {"known": False, "observe": True}
    scales = (100, 90, 80, 75, 70)
    samples = {(name, q): [] for name in windows for q in scales}
    with (folder / "phase_budget.csv").open("w", encoding="utf-8", newline="") as out:
        writer = csv.writer(out)
        writer.writerow("seed policy axis_pct total_s index_wait_s raw1_index raw2_index".split())
        for i, ((_, drive, marks, steps), path) in enumerate(zip(timelines, stages, strict=True)):
            travel = [round(row[1] * 1000) * units for row in path]
            assert sum(travel) == round(drive * 1000) * units
            # 6 RAW, 12 ROUGH and 6 STORAGE contacts per round.
            leads = dict(zip((0, 6, 18, 24, 30, 42), [sum(travel[:2]), *travel[2:-1]], strict=True))
            phase = leads[0] + (i % 36 - 1) * (step // 12)
            for (policy, q), series in samples.items():
                t = wait = 0
                first = []
                for j, record in enumerate(steps):
                    t += leads.get(j, 0)
                    arrival = t
                    t += fastest[group(j + 1, marks)] * q * (units // 100)
                    if j % 24 in (0, 2, 4):
                        k = (t - phase) // step
                        k += (m.COLORS.index(int(marks[j][3])) - k) % 3
                        start = phase + k * step
                        if t >= start + (PERIOD - HOLD) * units or (
                            windows[policy] and j % 24 == 0 and arrival > start + SPIN * units
                        ):
                            k += 3
                            start += 3 * step
                        assert k <= record[10] and (record[10] - k) % 3 == 0
                        if j % 24 == 0:
                            first.append(k)
                        extra = max(0, start + SPIN * units - t)
                        t += extra
                        wait += extra
                        assert start + SPIN * units <= t < start + (PERIOD - HOLD) * units
                    t += HOLD * units
                assert len(first) == 2
                t += travel[-1]
                row = (round(t / (units * 1000), 6), round(wait / (units * 1000), 6), *first)
                writer.writerow((i, policy, q, *row))
                series.append(row)
    result = {}
    for (policy, q), series in samples.items():
        total, waiting, _, _ = zip(*series)
        result[f"{policy}_{q}"] = dict(
            min=min(total),
            median=median(total),
            max=max(total),
            median_wait=median(waiting),
            le112=sum(t <= 112.0 for t in total),
            le132=sum(t <= 132.0 for t in total),
        )
    return dict(
        model="fixed drive per leg, same first-arrival phase and single near pocket, empirical minima; hypothetical only",
        cases=len(timelines),
        times=result,
    )
