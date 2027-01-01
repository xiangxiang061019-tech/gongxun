"""Indexed RAW1, alternate dwell and asynchronous FE feedback.

The default fixture has just one geometrically reachable cap. Shift the
*fixed angular origin* by 60 degrees and use a certified 2150 mm dock for
two near caps. Count completed same-window grasps by physical index,
never by the number of predictive hover candidates.
"""

from __future__ import annotations

import csv
from itertools import permutations
import math
from types import SimpleNamespace
import threading

from r1_base.link import bits
from r1_mission.actuators import Arm, ready
from r1_mission.match import Match
from r1_mission.polar_pick import _stopped_wrist
from r1_mission.race_preflight import stationary
from r1_mission.recorder import summarize
from live_match import Continuous, laboratory
import match_replay as m
from world32 import IndexedField, physical, Tabletop


def dump(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class Shifted(IndexedField):
    def angle(self, ts):
        age = ts - self.work.origin
        cycle = self.work.cycle
        n = math.floor(age / cycle)
        u = min(1.0, (age - n * cycle) / m.SPIN)
        index = n - 1 + u * u * (3 - 2 * u)
        return math.pi / 2 + index * math.tau / 3 + self.phase_correction + math.pi / 3


def raw(work, batch):
    work.arm.grip("open")
    return Shifted(work, batch)


class Observed(Tabletop):
    def __init__(self, work):
        super().__init__(work)
        self.trace = []

    def touch(self, closing):
        link, work = self.link, self.w
        z, x, r = link.data[9:12]
        if abs(r - 198.0) < 0.31 or not work.stage.startswith("RAW"):
            return super().touch(closing)
        assert closing and self.held is None and abs(z - work.height) < 0.36
        assert all(ready(link.state, k) for k in "zxr") and stationary(link.state)
        # Reconstruct the cap from absolute coordinates and actual jaw at
        # the closing command. A late restart must latch without unloading.
        u = work.t - work.origin
        n = math.floor(u / work.cycle + 1e-10)
        age = u - n * work.cycle
        px, py = physical(link)
        step = n - 1
        fraction = min(1.0, max(0.0, age / m.SPIN))
        step += fraction**2 * (3.0 - 2.0 * fraction)
        distance, color = min(
            (math.dist((px, py), (2470 + 100 * math.cos(a), 1200 + 100 * math.sin(a))), color)
            for i, color in enumerate(m.COLORS)
            for a in [math.pi * (4 + 2 * (step - i)) / 3]
        )
        expected = work.task.batch1.colors[len(self.trace)]
        assert color == expected and distance < 1.0, (work.seed, n, age, distance, color, expected)
        authorized = m.SPIN <= age and age + work.servo <= work.cycle + 1e-9
        self.trace.append(
            dict(
                cycle_ms=round(work.cycle * 1000),
                seed=work.seed,
                step=len(self.trace) + 1,
                requested=expected,
                index=n,
                age_ms=round(age * 1000, 6),
                closing_ms=link.ms,
                settled=int(authorized),
                x_mm=round(px, 6),
                y_mm=round(py, 6),
                error_mm=round(distance, 6),
                r_deg=round(r, 6),
                extension_mm=round(x, 6),
            )
        )
        self.held = color if authorized else "unknown"


class Done(Exception):
    pass


class FirstBatch(Match):
    def raw(self, batch):
        super().raw(batch)
        raise Done


def arrival_wire(route, first):
    from drive_replay import encode
    from r1_mission.transform import Transform
    import hashlib

    data = b"".join(
        encode((first,), Transform.at_start(route.points[0], deg))[0] for deg in (0.0, 2.46, 2.50)
    )
    return hashlib.sha256(data).hexdigest()


def fixed_arrival(route):
    """Reproduce the three historical close-time faults with their exact approach.

    Arrival timing is part of these stimuli. Rebuild the original lane under
    the same C2, corridor and wire checks. The full boundary sweep below
    independently repeats all three conditions on the current trajectory.
    """
    from dataclasses import replace
    from r1_mission import spline as sp, toppra as tp

    assert route.zone == 2 and route.points[2][0] == 2150
    curves, stats = sp.fly_curves(route.field, route.zone)
    i = next(i for i, c in enumerate(curves) if c.scan)
    curves[i] = replace(curves[i], ceiling=0.290)
    curves[i - 1] = replace(curves[i - 1], ceiling=0.295)
    first = tp.schedule(route.field, tp._clamp_fly_exit(curves) or curves, 1.0, sp.FLY, stats=stats)
    assert (
        arrival_wire(route, first)
        == "277c79391dfdd36dbb38469c20ed7a158e52f7f5f2b742344e2ed021965f3126"
    )
    return replace(route, flyby=first)


def trial(seed, cycle_ms, expect_stop=False, *, fixed=False, commands=None):
    code = m.codes(False)[(seed // 36) * 216 + seed % 36]
    work = Continuous(code, seed, dock=2150)
    if fixed:
        work.route = fixed_arrival(work.route)
    work.raw = raw.__get__(work)
    work.cycle = cycle_ms / 1000
    work.phase = (seed % 36 - 1) * work.cycle / 12
    with laboratory(work, lag=20 + 10 * ((seed // 2) % 5), phase=seed % 10 + 1) as link:
        work.bind(link)
        table = work.main = Observed(work)
        work.emit = lambda *args: None
        try:
            FirstBatch(work, seed + 1, lambda msg: None).execute(work.route)
        except Done:
            stopped = False
        except InterruptedError:
            stopped = True
        finally:
            if work.decoder:
                work.decoder_stop.set()
                work.qr.pulse.set()
                work.decoder.join(1)
        assert stopped == expect_stop, (cycle_ms, seed, table.trace)
        assert work.path == ["QR_FLYBY"]
        if commands is not None:
            for stamp, kind, cmd in link.requests:
                if kind in ("ARM_CMD", "SERVO_CMD"):
                    commands.append(
                        dict(
                            cycle_ms=cycle_ms,
                            seed=seed,
                            ms=stamp,
                            kind=kind,
                            cmd=cmd["cmd"],
                            axis=cmd.get("axis_or_param", -1),
                            goal=cmd.get("pos_or_closed", -1),
                            z=cmd.get("z_final_cmm", 0),
                            r=cmd.get("r_final_cdeg", 0),
                            x=cmd.get("x_final_cmm", 0),
                        )
                    )
        work.recorder.finish(not stopped, "phase replay")
        report = summarize(work.log)
        observed = report["stages"][1]["table_counts"]
        trace = table.trace
        confirmed = len(trace) - int(stopped)
        assert observed["picked"] == confirmed
        assert tuple(work.observed) == work.task.batch1.colors[:confirmed]
        assert [table.tray[i] for i in range(confirmed)] == work.observed
        assert len(table.tray) == confirmed and all(x["settled"] for x in trace[:confirmed])
        if stopped:
            assert confirmed == 1 and not trace[-1]["settled"]
            assert table.held == "unknown" and observed["onset"] == 1
            rest = [
                (name, c["cmd"])
                for t, name, c in link.requests
                if t > trace[-1]["closing_ms"] and name in ("ARM_CMD", "SERVO_CMD")
            ]
            assert rest and all(x == ("ARM_CMD", 4) for x in rest)
        else:
            assert confirmed == 3 and table.held is None and not work.arm.loaded
        # Every FE before a retry must be followed by a guarded pure Z lift.
        moves = [(t, cmd) for t, kind, cmd in link.requests if kind == "ARM_CMD"]
        recoveries = []
        for i, (start, cmd) in enumerate(moves):
            if cmd["cmd"] != 4 or cmd["axis_or_param"] != 0:
                continue
            next_move = next(((t, c) for t, c in moves[i + 1 :] if c["cmd"] != 4), None)
            if next_move is None:
                assert stopped
                continue
            now, after = next_move
            assert now - start >= 220 and after["cmd"] == 1 and after["axis_or_param"] == 0
            assert after["z_final_cmm"] >= 7500
            assert not (after["r_final_cdeg"] or after["x_final_cmm"])
            recoveries.append(now - start)
        assert len(recoveries) + int(stopped) == observed["onset"]
        data = link.data
        assert not data[22] and not data[23] and not data[55] and not data[60]
        assert data[50] >= 5.0 - 1e-8 and data[51] >= 8.0 and data[52] <= 5 and data[53] >= 75
        windows = [x["index"] for x in trace[:confirmed]]
        row = dict(
            cycle_ms=cycle_ms,
            seed=seed,
            zone=work.zone,
            order=code[:3],
            fixed=int(fixed),
            wire=arrival_wire(work.route, work.route.flyby),
            confirmed=confirmed,
            same_window=confirmed - len(set(windows)),
            same_hover=observed["same_hover"],
            onset=observed["onset"],
            stopped=int(stopped),
            recovered=len(recoveries),
            first_recovery_ms=min(recoveries, default=0),
            gap_mm=round(data[50], 6),
            outside_mm=round(data[51], 6),
        )
        return row, trace


class Reports:
    """Distinct host/MCU ages, an FE cache jump and invalid reports."""

    def __init__(self, mode):
        self.mode = mode
        self.last = 0

    def wait(self, predicate, timeout, *, after, cancel):
        assert timeout == 0.66 and after > 100_000_000 and cancel is not None
        mode = self.mode
        for i in range(27):
            stamp = after + 20_000_000 * (i + 1)
            tick = (0xFFFFFFC0 + i * 20) & 0xFFFFFFFF
            s = dict(
                z_cmm=4851,
                z_stat=18,
                x_stat=82,
                r_stat=82,
                z_fault=0,
                x_fault=0,
                r_fault=0,
                tray_flags=11,
                grip_flags=11,
                grip_pos=2070,
                sys_flags=bits("STOPPED"),
                tick_ms=tick,
                received_ns=stamp,
                safety_fault_code=0,
                wheel_fault_mask=240,
                traj_state=4,
                fl_rpm_x10=0,
                fr_rpm_x10=0,
                rr_rpm_x10=0,
                rl_rpm_x10=0,
                vx_mms=0,
                vy_mms=0,
                wz_cdps=0,
            )
            if mode == "shift" and not i:
                s.update(z_cmm=5043)
            if mode == "held" and i == 2:
                s.update(grip_flags=43)
            if mode == "cancel" and i == 2:
                cancel.set()
            if mode == "contact_unknown":
                s.update(grip_flags=0)
            if mode == "grip_angle":
                s.update(grip_pos=1150)
            if mode == "z_range":
                s.update(z_cmm=3964)
            if mode == "fault":
                s.update(x_fault=1)
            if mode == "wheel":
                s.update(wz_cdps=190)
            if mode == "arch":
                s["sys_flags"] |= bits("ARCH_ACT")
            if mode == "moving":
                s.update(r_stat=50)
            if mode == "repeat_host":
                s.update(received_ns=after + 20_000_000)
            if mode == "repeat_mcu":
                s.update(tick_ms=0)
            if mode == "duplicate":
                s.update(received_ns=after + 20_000_000, tick_ms=1)
            if mode == "sparse" and i % 6:
                continue
            if mode == "drift":
                s.update(z_cmm=4851 - 8 * i)
            if mode == "oscillate":
                s.update(z_cmm=4851 + 20 * (1 if i % 2 else -1))
            if mode == "slow_host":
                s.update(received_ns=after + 4_000_000 * (i + 1))
            if mode == "slow_mcu":
                s.update(tick_ms=i * 4)
            self.last = i
            if predicate(s):
                return s
        raise TimeoutError("no release")


def replay_reports(folder):
    expected = dict(
        clean="accept",
        shift="accept",
        held="interrupt",
        cancel="interrupt",
        contact_unknown="timeout",
        grip_angle="timeout",
        z_range="interrupt",
        fault="fault",
        wheel="interrupt",
        arch="timeout",
        moving="timeout",
        repeat_host="interrupt",
        repeat_mcu="interrupt",
        duplicate="timeout",
        sparse="timeout",
        drift="timeout",
        oscillate="timeout",
        slow_host="timeout",
        slow_mcu="timeout",
    )
    rows = []
    for mode, want in expected.items():
        link = Reports(mode)
        cfg = SimpleNamespace(grip=lambda: (1150, 1595, 2070))
        arm = Arm(link, cfg, threading.Event())
        try:
            s = _stopped_wrist(arm, 40.0)
            assert s["z_cmm"] == 4851 and link.last == 6 + int(mode == "shift")
            got = "accept"
        except InterruptedError:
            got = "interrupt"
        except RuntimeError:
            got = "fault"
        except TimeoutError:
            got = "timeout"
        assert got == want, mode
        rows.append(dict(mode=mode, action=got, last=link.last))
    dump(folder / "rest.csv", rows)
    return len(rows)


def boundary(folder):
    """Cross all 36 initial phases with each critical cycle, on the active route.

    Replay the physical window and complete command stream. Expected outcomes
    are regression checks. They are never inputs to either controller.
    """
    rows, jaws, commands = [], [], []
    periods = {}
    for cycle in (5400, 5440, 5500):
        for seed in range(36):
            closing = (cycle == 5440 and seed in (1, 2, 3, 4, 5, 8, 9)) or (
                cycle == 5500 and 1 <= seed <= 11
            )
            row, trace = trial(seed, cycle, closing, commands=commands)
            retry = (cycle == 5400 and 1 <= seed <= 11) or (
                cycle == 5440 and seed in (6, 7, 10, 11)
            )
            assert row["recovered"] == int(retry)
            if retry:
                assert trace[1]["index"] > trace[0]["index"]
            rows.append(row)
            jaws.extend(trace)
        subset = rows[-36:]
        periods[str(cycle)] = dict(
            latched=sum(x["stopped"] for x in subset),
            recovered=sum(x["recovered"] for x in subset),
            confirmed=sum(x["confirmed"] for x in subset),
        )
        print("boundary", cycle, periods[str(cycle)], flush=True)
    dump(folder / "boundary.csv", rows)
    dump(folder / "boundary_jaws.csv", jaws)
    dump(folder / "boundary_bus.csv", commands)
    return dict(
        cases=len(rows),
        commands=len(commands),
        periods=periods,
        confirmed=sum(x["confirmed"] for x in rows),
        latched=sum(x["stopped"] for x in rows),
        recovered=sum(x["recovered"] for x in rows),
        peak_mm=max(x["error_mm"] for x in jaws if x["settled"]),
    )


def run(folder):
    feedback_cases = replay_reports(folder)
    rows, contacts = [], []
    cases = [(i, 4300, False) for i in range(216)]
    cases += [(i, 6400, False) for i in range(1, 12)]
    cases += [(9, 5400, True), (1, 5440, True), (1, 5500, True)]
    for seed, cycle, late in cases:
        row, trace = trial(seed, cycle, late, fixed=late)
        rows.append(row)
        contacts.extend(trace)
        if len(rows) % 54 == 0:
            print("phase", len(rows), "/", len(cases), flush=True)
    dump(folder / "shift.csv", rows)
    dump(folder / "shift_jaws.csv", contacts)
    ordinary = [x for x in rows if x["cycle_ms"] == 4300]
    long = [x for x in rows if x["cycle_ms"] == 6400]
    assert set(x["order"] for x in ordinary) == {"".join(p) for p in permutations("156")}
    assert all(x["same_window"] == 1 for x in long)
    recoveries = [x["first_recovery_ms"] for x in rows if x["recovered"]]
    return dict(
        feedback=feedback_cases,
        boundary=boundary(folder),
        attempted=len(rows),
        ordinary=len(ordinary),
        confirmed=sum(x["confirmed"] for x in rows),
        same_4300=sum(x["same_window"] for x in ordinary),
        same_6400=sum(x["same_window"] for x in long),
        hovers=sum(x["same_hover"] for x in ordinary),
        recovered=sum(x["recovered"] for x in rows),
        latched=sum(x["stopped"] for x in rows),
        earliest_ms=min(recoveries),
        error_mm=max(x["error_mm"] for x in contacts if x["settled"]),
    )
