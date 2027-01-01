"""Optical mechanical fixtures; the two configuration channels use the real V6.2 C parser."""

import math
from r1_mission import backlash
from r1_mission.race_preflight import readback
from link_replay import Plant
from unittest.mock import patch
import commission_checks as cc


def backlash_trial(rig):
    rig.release = None
    rig.set_grip(False)
    rig.move(cc.bench.VIEW)
    orig_link = rig.drive.link
    physical = {"x": 0.0, "r": 0.0}

    def move(goal, *, axis=None, **kwargs):
        now = cc.positions(rig.state)
        values = rig.move(goal, axis=axis, **kwargs)
        for k in ("x", "r"):
            d = values[k] - now[k]
            if abs(d) < 0.01:
                continue
            c = rig.arm.cfg
            gap, trim = (0.8, c.x_backlash_mm) if k == "x" else (0.46, c.r_backlash_deg)
            physical[k] = math.copysign(1.0, d) * (trim - 0.5 * gap)
        return values

    render = rig.frame

    def photo():
        state = dict(rig.state)
        try:
            rig.state["x_cmm"] += round(100 * physical["x"])
            rig.state["r_cdeg"] += round(100 * physical["r"])
            return render()
        finally:
            rig.state.update(state)

    with Plant() as peer, patch.object(rig.arm, "move", move), patch.object(rig, "frame", photo):
        peer.ready(rig.cfg)
        rig.drive.link = peer.link
        result = rig.call("measure_backlash", unidirectional_approach=True)
        for k, raw, expected in [
            ("x_backlash_mm", "x_backlash_cmm", 0.4),
            ("r_backlash_deg", "r_backlash_cdeg", 0.23),
        ]:
            assert abs(result[k] - expected) < 0.025 and result[raw] == round(100 * result[k])
        assert all(abs(result["after"][k]["gap"]) < 0.05 for k in ("x", "r"))
        readback(peer.link.fresh(diag=True), rig.cfg)
        assert rig.cfg.unidirectional_approach
        evidence = [frame.fields() for frame in peer.sent_commands() if frame.name == "ARM_CMD"]
        assert {k["axis_or_param"] for k in evidence if k["cmd"] == 7} >= {3, 5, 6}
        old = rig.paths.arm.read_bytes()
        with patch.object(backlash, "update_file", side_effect=RuntimeError("disk full")):
            cc.reject(
                lambda: rig.call("backlash", r_backlash_deg=0.01, x_backlash_mm=0.7), "disk full"
            )
        readback(peer.link.fresh(diag=True), rig.cfg)
        assert rig.paths.arm.read_bytes() == old
        for bad in (-0.01, 3.01, float("nan"), True):
            cc.reject(lambda: rig.call("backlash", r_backlash_deg=bad, x_backlash_mm=0.0))
        for r, x in [(3.0, 0.0), (0.08, 0.38), (0.0, 0.0)]:
            read = rig.call(
                "backlash", r_backlash_deg=r, x_backlash_mm=x, unidirectional_approach=False
            )
            readback(peer.link.fresh(diag=True), rig.cfg)
            assert read["r_backlash_cdeg"] == round(100 * r) and read["x_backlash_cmm"] == round(
                100 * x
            )
        result["config"] = dict(
            pairs=3,
            rollback_verified=True,
            rejections=4,
            diag_bytes=len(next(f.payload for _, f in peer.received if f.name == "DIAG_SNAPSHOT")),
        )
    rig.drive.link = orig_link
    return result


def releases(rig):
    rig.visible_cap = True
    rig.release = None
    observations = []
    base_grip = rig.grip
    bias = (1.25, -0.85)

    def grip(mode):
        was = rig.arm.loaded
        state = base_grip(mode)
        if was and mode == "open":
            rig.release += bias
        return state

    with patch.object(rig.arm, "grip", grip):
        for i in (2, 1, 3):
            rig.release = None
            q = rig.call("measure_release", stage="STORAGE_1", slot=rig.slot, ring=i, color=1)
            truth = math.dist(rig.release, (150.0 * (2 - i), -200.0))
            assert abs(q["offset_mm"] - truth) < 0.25
            assert math.dist((q["dx_mm"], q["dy_mm"]), bias) < 0.4
            old = rig.paths.poses.read_bytes()
            cc.reject(lambda: rig.call("apply_release", token="mismatch"), "一次")
            assert old == rig.paths.poses.read_bytes()
            token = q.pop("token")
            response = rig.call("apply_release", token=token)
            assert response["ring_trim"][str(i)] == q["suggested"]
            cc.reject(lambda: rig.call("apply_release", token=token), "一次")
            rig.release = None
            rig.call("test_place", stage="STORAGE_1", slot=rig.slot, ring=i)
            corrected = math.dist(rig.release, (150.0 * (2 - i), -200.0))
            assert corrected < 0.32 and corrected < truth * 0.35
            observations.append(dict(ring=i, before_mm=truth, after_mm=corrected, measured=q))
    return observations


def first_release(rig):
    """Independent scan on the first physical drop, before the six ring releases."""
    from r1_mission.drop_calibration import measured_base
    from r1_mission.hand_eye import scanned_model
    from r1_vision.calibration import one_centroid
    from r1_vision.optics_undistort import Optics

    scan = rig.cfg.hand_eye_scan
    proof, evidence = scan["parallax"], scan["release_base"]
    lens = Optics.load(scan["optics"])
    high, low = evidence["high_px"], evidence["low_px"]
    assert measured_base(scan, proof, high, low) == evidence
    assert evidence["spread_mm"] < 0.12 and evidence["centroid_gap_mm"] < 0.3
    model = scanned_model(rig.cfg)
    angle = math.degrees(model.theta0_rad)
    assert abs(model.L0_mm - 180.0) < 0.15 and abs(angle) < 0.04

    def shifted(p, z):
        H = scan["H_cam_mm"]
        q = lens.point(complex(*p))
        shifted_ray = q + 2.0 * scan["ppm"] * H / (H + z - scan["view_pose"]["z"])
        r = lens.raw(shifted_ray)
        return [r.real, r.imag]

    a = shifted(high, proof["high_z_mm"])
    b = shifted(low, proof["low_z_mm"])
    rejects = []
    for key, u, v in [("high", a, low), ("low", high, b), ("both", a, b)]:
        cc.reject(lambda: measured_base(scan, proof, u, v), "双高度实测底边")
        rejects.append(key)

    # On axis the far rim is hidden. Do not apply the later verification
    # shortcut to first-drop measurements.
    import numpy as np

    rig.move(cc.bench.VIEW)
    rig.release = np.array([0.0, -210.0])
    assert one_centroid(rig.frame(), 1, lens, 64.0, with_base=True) is None
    rig.release = None
    return dict(
        length_mm=model.L0_mm,
        theta_deg=angle,
        h_eff_mm=proof["h_eff_mm"],
        base=evidence,
        rejected=rejects + ["hidden_cap"],
    )


def run(folder):
    _, rig = cc.optical(folder / "optical")
    return dict(
        first_release=first_release(rig),
        backlash=backlash_trial(rig),
        releases=releases(rig),
    )
