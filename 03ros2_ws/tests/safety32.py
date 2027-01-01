"""Fault injections at the actual V6.2 arm boundary. No inferred grip successes."""

import csv
from itertools import product
from pathlib import Path
from r1_base.link import bits
from r1_base.protocol import Frame, ARM_ARCH_WAIT_TRAY
from r1_mission.actuators import command
from r1_mission.recorder import summarize
from live_match import Continuous, laboratory
import match_replay as m


def dump(path, rows):
    with path.open("w", encoding="utf8", newline="") as fp:
        out = csv.DictWriter(fp, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def hover(folder):
    """Measure actual 50 Hz completion reports, including the R shaper."""
    import threading
    from r1_mission.actuators import Arm

    rows = []
    for phase in (1, 4, 7, 10):
        w = Continuous(m.codes(False)[0], 0)
        with laboratory(w, phase=phase) as link:
            arm = Arm(link, w.cfg, threading.Event())
            for height, dx, dr in (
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
            ):
                p = arm.move(dict(z=height, x=20.0, r=90.0))
                count = len(link.requests)
                start = link.ms
                reject = abs(dx) > 4.0 or abs(dr) > 3.0 or (height < 75 and abs(dr) >= 0.27)
                none = abs(dx) < 0.3 and abs(dr) < 0.27
                goal = dict(z=height - 18.0, x=p["x"] + dx, r=p["r"] + dr)
                try:
                    final = arm.trim_hover(goal)
                except ValueError:
                    assert reject
                    final = p
                else:
                    assert not reject
                issued = [c for t, k, c in link.requests[count:] if k == "ARM_CMD"]
                kind = "veto" if reject else "hold" if none else "xr" if dr else "x"
                if reject or none:
                    assert not issued and link.ms == start
                else:
                    assert len(issued) == 1
                    cmd = issued[0]
                    if dr:
                        assert cmd["cmd"] == 2 and cmd["flags"] == 2
                        assert cmd["z_cruise_cmm"] == cmd["z_final_cmm"] == round(height * 100)
                    else:
                        assert cmd["cmd"] == cmd["axis_or_param"] == 1
                    assert (
                        abs(final["x"] - goal["x"]) <= 0.035
                        and abs(final["r"] - goal["r"]) <= 0.035
                    )
                assert not link.data[6] and abs(link.data[9] - height) < 0.035 and not link.data[3]
                rows.append(
                    dict(
                        phase=phase,
                        z=height,
                        start_x=p["x"],
                        start_r=p["r"],
                        dx=dx,
                        dr=dr,
                        kind=kind,
                        commands=len(issued),
                        duration_ms=link.ms - start,
                        actual_z=round(link.data[9], 5),
                        x=final["x"],
                        r=final["r"],
                    )
                )
    dump(folder / "hover.csv", rows)

    def interval(kind):
        v = [r["duration_ms"] for r in rows if r["kind"] == kind]
        return [min(v), max(v)]

    return dict(
        cases=len(rows),
        x_ms=interval("x"),
        r_ms=interval("xr"),
        denied=sum(r["kind"] == "veto" for r in rows),
    )


def compensated(folder):
    """Repeated direction changes in a complete V6.2 mission.

    These runs validate command acceptance, encoder limits and order, not
    real-world object displacement. The C plant has no mechanical lash.
    """
    from r1_mission.match import Match
    from r1_mission.race_preflight import readback

    rows = []
    for seed, (r, x), one in product(
        (0, 35), ((0.20, 0.20), (0.23, 0.40), (3.0, 3.0)), (False, True)
    ):
        code = m.codes(False)[seed]
        w = Continuous(code, seed)
        w.cfg.x_backlash_mm = x
        w.cfg.r_backlash_deg = r
        w.cfg.unidirectional_approach = one
        with laboratory(w, phase=seed % 10 + 1) as link:
            w.bind(link)
            readback(link.fresh(diag=True), w.cfg)
            updates = []
            result = Match(w, seed + 1, updates.append).execute(w.route)
            assert result == code and updates[-1]["completed"] == 24
            assert tuple(w.observed) == w.task.batch1.colors + w.task.batch2.colors
            assert len(link.contacts) == 48 and link.tray_commands == 24
            assert (
                not link.data[22] and not link.data[23] and not link.data[55] and not link.data[60]
            )
            assert link.data[52] <= 5.0 and link.data[53] >= w.cfg.r_safe_z
            assert link.data[50] >= 5.0 - 1.0e-8 and link.data[51] >= 8.0
            assert abs(link.data[10]) < 0.03 and abs(w.arm.pose()["r"] - w.cfg.travel.r) < 0.035
            # For small amounts also require the original, uncompensated
            # contact tolerances on all physical encoders without adjustment.
            if x == 0.2:
                assert len(m.inventory(w, code, w.height)) == 48
            trace = [cmd for t, k, cmd in link.requests if k == "ARM_CMD"]
            approaches = sum(
                cmd["cmd"] == 2 and cmd["x_final_cmm"] == round(100 * x) + 80 for cmd in trace
            )
            retracts = sum(
                cmd["cmd"] == 1 and cmd["axis_or_param"] == 1 and cmd["x_final_cmm"] == 0
                for cmd in trace
            )
            assert approaches >= 6 and approaches == retracts, (approaches, retracts)
            # Check all twelve optional precision approaches at the packet level.
            preceding = 0
            moves = [cmd for cmd in trace if cmd["cmd"] in (1, 2)]
            for a, b in zip(moves, moves[1:]):
                if (
                    b["cmd"] == 2
                    and b["z_final_cmm"] in (600, 6600)
                    and not b["flags"] & 2
                    and b["x_final_cmm"] - a["x_final_cmm"] == 100
                    and b["r_final_cdeg"] - a["r_final_cdeg"] == 150
                ):
                    preceding += 1
                    assert a["z_final_cmm"] == round(w.cfg.transfer_z * 100)
            assert preceding == (12 if one else 0), preceding
            rows.append(
                dict(
                    seed=seed,
                    r=r,
                    x=x,
                    positive=int(one),
                    approaches=approaches,
                    retracts=retracts,
                    precision=preceding,
                    contacts=len(link.contacts),
                    landings=link.tray_commands,
                    elapsed=w.t,
                    final_x_mm=link.data[10],
                    max_travel_x_mm=link.data[52],
                    min_travel_z_mm=link.data[53],
                    min_gap_mm=link.data[50],
                    outside_mm=link.data[51],
                )
            )
    dump(folder / "compensated.csv", rows)
    return dict(
        cases=len(rows),
        contacts=sum(q["contacts"] for q in rows),
        positive_steps=sum(q["precision"] for q in rows),
        max_travel_x_mm=max(q["max_travel_x_mm"] for q in rows),
    )


def tray(folder):
    rows = []
    for loaded, gate, slot in product((False, True), (75, 85, 100), range(3)):
        cfg = m.config(40, gate=gate)
        data = command(cfg, cfg.tray_pose(), slot=slot, wait_tray=True, loaded=loaded)
        cmd = Frame("ARM_CMD", 1, data).fields()
        assert cmd["flags"] & ARM_ARCH_WAIT_TRAY and cmd["cmd"] == 2
        assert cmd["tray_pos"] == m.SLOTS[slot] and cmd["z_final_cmm"] == 10900
        for delay, phase in product((0, 35, 540, 925, 1250, 1800, 2750), range(20)):
            # Motor rig checks every 1 ms that an unconfirmed tray neither
            # receives a landing frame nor sees physical downward motion.
            d = m.motor_event(
                data, 4000 if loaded else 13400, 2000, 9000, loaded, gate * 100, phase, delay
            )
            ready = d[14] + delay
            assert not d[11] and d[12] >= ready and d[0] > d[12] and abs(d[1] - 10900) < 36
            rows.append(
                dict(
                    loaded=int(loaded),
                    gate=gate,
                    slot=slot,
                    phase=phase,
                    delay=delay,
                    trigger=d[14],
                    ready=ready,
                    landing=d[12],
                    finish=d[0],
                    z_cmm=d[1],
                )
            )
    dump(folder / "tray.csv", rows)
    return dict(
        cases=len(rows),
        max_delay_ms=max(r["delay"] for r in rows),
        min_slack_ms=min(r["landing"] - r["ready"] for r in rows),
        invalid_descents=0,
    )


def veto(folder):
    rows = []
    for seed, offset in product((1, 2), (64, 102, 155, 190, 224, 296)):
        w = Continuous(m.codes(False)[seed], seed)
        w.veto_ms = offset
        with laboratory(w, phase=seed % 10 + 1) as link:
            w.bind(link)
            w.arrive(w.drive.launch_leg, True)
            w.recorder.stage("RAW_PICK_1")
            table = w.raw(w.task.batch1)
            target = w.task.batch1.colors[0]
            halted = False
            try:
                table.pick(target)
            except InterruptedError:
                halted = True
            ts, z, soe = w.veto_observed
            cmds = [(t, c) for t, k, c in link.requests if k == "ARM_CMD" and t >= ts]
            assert cmds and cmds[0][1]["cmd"] == 4 and cmds[0][1]["axis_or_param"] == 0
            assert link.data[61] and not link.data[55]
            # Abort if closure has started. Do not retry with unknown payload.
            moves = [(t, c) for t, c in cmds if c["cmd"] != 4]
            assert halted == (offset == 296), (seed, offset, z, cmds, link.ms)
            if halted:
                assert not moves and not w.observed
                recovery = 0
            else:
                t, cmd = moves[0]
                assert t - ts >= 140 and cmd["cmd"] == 1 and cmd["axis_or_param"] == 0
                assert (
                    cmd["z_final_cmm"] >= 7500
                    and not cmd["r_final_cdeg"]
                    and not cmd["x_final_cmm"]
                )
                assert w.observed == [target] and w.arm.loaded
                assert len(link.contacts) == 1 and link.contacts[0][0] > soe + 1.0
                recovery = t - ts
            w.recorder.finish(not halted, "injected")
            report = summarize(w.log)
            assert sum(s["onsets"] for s in report["stages"]) == 1
            rows.append(
                dict(
                    seed=seed,
                    offset=offset,
                    halted=int(halted),
                    z_mm=round(z, 4),
                    requested_ms=ts,
                    recover_ms=recovery,
                    fe=int(link.data[61]),
                    observed=len(w.observed),
                    contacts=len(link.contacts),
                )
            )
    dump(folder / "veto.csv", rows)
    return dict(
        cases=len(rows),
        latched=sum(x["halted"] for x in rows),
        vertical_recovery=sum(x["observed"] for x in rows),
        stop_frames=sum(x["fe"] for x in rows),
    )


def envelope(folder):
    """Revoke arm clearance at upload ACK and in motion on both launches."""
    rows = []
    for seed, fly, after, (axis, value) in product(
        (0, 1), (True, False), (False, True), (("x_cmm", 501), ("x_cmm", -1), ("z_cmm", 7499))
    ):
        work = Continuous(m.codes(False)[seed], seed, fly=fly)
        with laboratory(work) as link:
            received = link.fresh

            def inject(*, diag=False):
                state = received(diag=diag)
                if diag or not link.requests:
                    return state
                # These are host observations only. Do not write to the
                # underlying V6.2 arm state or its DMA encoder observations.
                if (not after and link.requests[-1][1] == "TRAJ_COMMIT") or (
                    after and state["traj_state"] == 3
                ):
                    return {**state, axis: value}
                return state

            link.fresh = inject
            try:
                work.bind(link)
                work.drive.finish()
            except RuntimeError as err:
                assert "X" in str(err) and "Z" in str(err), err
            else:
                raise AssertionError(("clearance not revoked", axis, value, after))
            assert link.starts == int(after)
            assert bool(link.abort) == after and not work.drive.active
            rows.append(
                dict(
                    seed=seed,
                    fly=int(fly),
                    after=int(after),
                    field=axis,
                    value=value,
                    starts=link.starts,
                    aborts=int(bool(link.abort)),
                )
            )
    dump(folder / "envelope.csv", rows)
    return dict(
        cases=len(rows),
        before=sum(not r["after"] for r in rows),
        aborts=sum(r["aborts"] for r in rows),
        unauthorized_starts=0,
    )


def tx_gate(folder):
    """Stop while the very first ticket is queued or a retry is pending."""
    import threading
    from r1_base.link import Link
    from r1_base.protocol import pack

    rows = []
    for name, payload in (
        ("TRAJ_CTRL", pack("TRAJ_CTRL", action=1, token=620)),
        (
            "TRAJ_CTRL",
            pack("TRAJ_CTRL", action=4, token=621, dx_dmm=4, timeout_ms=4500, vmax_mms=80),
        ),
        ("ARM_CMD", pack("ARM_CMD", cmd=1, axis_or_param=1, x_final_cmm=148)),
        ("SERVO_CMD", pack("SERVO_CMD", cmd=1, servo_id=1, pos_or_closed=1200, spd_or_open=1500)),
    ):
        for retry in (False, True):
            cancel = threading.Event()
            entered = threading.Event()
            sent = []
            errors = []

            def write(data):
                sent.append(data)
                if retry:
                    cancel.set()

            link = Link(writer=write)
            lock = link.tx

            class Observed:
                def __enter__(self):
                    entered.set()
                    return lock.__enter__()

                def __exit__(self, *args):
                    return lock.__exit__(*args)

            link.tx = Observed()

            def worker():
                try:
                    link.request(name, payload, timeout=0.06, cancel=cancel)
                except BaseException as e:
                    errors.append(type(e))

            with lock:
                thread = threading.Thread(target=worker, daemon=True)
                thread.start()
                assert entered.wait(1.0)
                if not retry:
                    cancel.set()
                    link.emergency()
            thread.join(2.0)
            assert not thread.is_alive() and not link.pending and errors == [InterruptedError]
            assert len(sent) == (1 if retry else 2)
            rows.append(
                dict(
                    name=name,
                    action=payload[0],
                    retry=int(retry),
                    writes=len(sent),
                    pending=len(link.pending),
                    after_stop=0,
                )
            )
    dump(folder / "stop_queue.csv", rows)
    return dict(cases=len(rows), pending=0, after_stop=0)


def preload(folder):
    """Folding may overlap inactive writes, never START or a station NUDGE."""
    rows = []
    modes = (
        "ready",
        "no_ack",
        "cancel",
        "wheel",
        "x",
        "z",
        "axis",
        "grip",
        "token",
        "error",
        "epoch",
        "stale",
        "wrong_leg",
        "other_stop",
    )
    for seed, mode in product((0, 1), modes):
        w = Continuous(m.codes(False)[seed], seed)
        # One complete arrival. Park the open wrist above the same slot
        # as after unloading, and run the real split Z,X,R fold.
        with laboratory(w, phase=seed + 1) as link:
            w.bind(link)
            w.arrive(w.drive.launch_leg, True)
            w.arm._at_slot(0)
            assert link.starts == 1 and w.arm.check()["x_cmm"] > 500
            leg = w.route.legs[2]
            send = link.request
            seen = {}

            def request(name, payload, **kwargs):
                if name in ("TRAJ_BEGIN", "TRAJ_COMMIT"):
                    assert link.starts == 1 and abs(link.data[3]) < 0.001
                    seen[name] = (link.ms, link.state["x_cmm"])
                if name == "TRAJ_CTRL" and Frame(name, 0, payload).fields()["action"] == 1:
                    seen[name] = (link.ms, link.state["x_cmm"])
                result = send(name, payload, **kwargs)
                if name == "TRAJ_COMMIT" and mode == "no_ack":
                    raise TimeoutError("injected post-COMMIT ACK loss")
                return result

            link.request = request
            try:
                w.depart(leg)
                assert w.drive.prepared and link.state["traj_state"] == 2
                assert (
                    not w.drive.active
                    and abs(link.data[3]) < 0.001
                    and abs(link.data[4]) < 0.005
                    and link.starts == 1
                )
                token = w.drive.prepared[0]
                fresh = link.fresh

                def inject(*, diag=False):
                    state = fresh(diag=diag)
                    if diag:
                        return state
                    edits = {
                        "wheel": {"fl_rpm_x10": 50},
                        "x": {"x_cmm": 501},
                        "z": {"z_cmm": 7499},
                        "axis": {"x_stat": 32},
                        "grip": {"grip_flags": 43},
                        "token": {"traj_token": token + 1},
                        "error": {"traj_err": 2},
                        "epoch": {"ops_epoch_id": state["ops_epoch_id"] + 1},
                        "stale": {"received_ns": 1},
                    }
                    return {**state, **edits.get(mode, {})}

                link.fresh = inject
                if mode == "cancel":
                    w.arm.cancel.set()
                if mode == "other_stop":
                    link.interrupt = 1
                w.drive.begin(leg if mode != "wrong_leg" else w.route.legs[3])
                assert mode == "ready" and w.drive.active
                state = w.drive.finish()
                assert state["traj_state"] == 4 and not link.abort
            except (TimeoutError, InterruptedError, RuntimeError):
                if mode == "ready":
                    raise
                assert link.abort and link.state["traj_state"] == 5
            assert not w.drive.active and not w.drive.prepared
            ok = mode == "ready"
            assert link.starts == 1 + ok and ("TRAJ_CTRL" in seen) == ok
            prepare, x = seen["TRAJ_BEGIN"]
            commit, b = seen["TRAJ_COMMIT"]
            run, y = seen.get("TRAJ_CTRL", (0, -1))
            assert prepare < commit and x > 500 and b > 500
            if ok:
                assert run > commit and 0 <= y <= 475
            rows.append(
                dict(
                    seed=seed,
                    mode=mode,
                    begin_ms=prepare,
                    commit_ms=commit,
                    start_ms=run,
                    x_begin_cmm=x,
                    x_commit_cmm=b,
                    x_start_cmm=y,
                    starts=link.starts - 1,
                    aborts=int(link.abort is not None),
                )
            )
    dump(folder / "preload.csv", rows)
    return dict(
        cases=len(rows),
        starts=sum(r["starts"] for r in rows),
        aborts=sum(r["aborts"] for r in rows),
        unauthorized_starts=0,
    )


def terminal(folder):
    """Late feedback at DONE. Recreate an apparently quiet pair followed
    by a delayed non-zero wheel and an interval without a fresh wheel scan."""
    rows = []
    for seed, roll in product((48, 49), (False, True)):
        work = Continuous(m.codes(False)[seed], seed)
        with laboratory(work, lag=60, phase=seed % 10 + 1) as link:
            work.bind(link)
            received = link.fresh
            start = None

            def inject(*, diag=False):
                nonlocal start
                state = received(diag=diag)
                if diag or state["traj_state"] != 4:
                    return state
                if start is None:
                    start = link.ms
                t = link.ms - start
                tick = (0xFFFFFFC0 + t) & 0xFFFFFFFF if roll else state["tick_ms"]
                return dict(
                    state,
                    tick_ms=tick,
                    sys_flags=state["sys_flags"] | bits("STOPPED"),
                    fl_rpm_x10=19 if 60 <= t < 140 else 0,
                    fr_rpm_x10=0,
                    rl_rpm_x10=0,
                    rr_rpm_x10=0,
                    vx_mms=0,
                    vy_mms=0,
                    wz_cdps=0,
                    wheel_fault_mask=0 if 140 <= t < 280 else 240,
                )

            link.fresh = inject
            state = work.drive.finish()
            assert state["wheel_fault_mask"] == 240 and not work.drive.active
            assert link.ms - start >= 300 and link.data[3] < 0.001 and abs(link.data[4]) < 0.005
            rows.append(
                dict(
                    seed=seed,
                    rollover=int(roll),
                    release_ms=link.ms - start,
                    speed_mps=link.data[3],
                    spin_rads=link.data[4],
                )
            )
    dump(folder / "terminal.csv", rows)
    return dict(cases=len(rows), earliest_ms=min(x["release_ms"] for x in rows))


def run(folder):
    import restart32

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    return dict(
        tx_gate=tx_gate(folder),
        preload=preload(folder),
        hover=hover(folder),
        compensated=compensated(folder),
        tray=tray(folder),
        veto=veto(folder),
        restart=restart32.run(folder),
        envelope=envelope(folder),
        terminal=terminal(folder),
    )
