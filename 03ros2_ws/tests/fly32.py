"""Actual QrEngine and Workcell with simulated SOEs and the complete two-board plant."""

import csv
from itertools import product
import math
from types import SimpleNamespace as NS
import threading

from contextlib import contextmanager
import cv2
import numpy as np
import qrcode
from r1_vision.qr import QrEngine, Decoder
from r1_mission.actuators import ready
from r1_mission.race_preflight import stationary
from live_match import Continuous, laboratory, OpticalFixture

CODE = "561+132+165+321"


def close_during_decode():
    entered, release = threading.Event(), threading.Event()

    def decode(delay):
        if delay:
            entered.set()
            assert release.wait(2)
        return CODE

    seen = []
    engine = QrEngine(decoder=NS(decode=decode), publish=seen.append)
    engine.reset(1, 1)
    engine.begin(2)
    assert not engine.offer(NS(exposure_ns=10, bgr=False), now_ns=11)
    t = threading.Thread(
        target=engine.offer, args=(NS(exposure_ns=20, bgr=True),), kwargs=dict(now_ns=21)
    )
    t.start()
    assert entered.wait(1)
    assert engine.cross(1) is None
    release.set()
    t.join(1)
    assert not t.is_alive() and not engine.code.latched and len(seen) == 1
    engine.begin(30)
    assert not engine.offer(NS(exposure_ns=40, bgr=False), now_ns=41)
    assert not engine.offer(NS(exposure_ns=40, bgr=False), now_ns=42)
    assert engine.offer(NS(exposure_ns=50, bgr=False), now_ns=51).text == CODE
    engine.reset(2, 60)
    try:
        engine.cross(1)
    except RuntimeError:
        pass
    else:
        raise AssertionError("stale run voted")


class ImageLane(OpticalFixture):
    """Use the deterministic exposure schedule but feed real JPEG pixels.

    Optical availability is scripted, including a saturated glare stripe.
    The code, its validity and the two-frame decision come from the deployed
    Decoder and QrEngine. Host decode wall time is not plant time.
    """

    def __init__(self, w, mode, out):
        super().__init__(w, mode)
        self.out = out
        self.votes = []
        self.clear = self.glare = 0
        self.engine.decoder = Decoder()
        self.image = np.asarray(qrcode.make(CODE).convert("L"))
        self.board = np.array(
            [
                [0, 0],
                [self.image.shape[1], 0],
                [self.image.shape[1], self.image.shape[0]],
                [0, self.image.shape[0]],
            ],
            np.float32,
        )

    @contextmanager
    def latest(self, seq, timeout):
        with super().latest(seq, timeout) as v:
            visible = bool(v.bgr)
            n = self.seq
            x, y, a = self.w.link.actual()
            # Translate the patch as a function of the actual chassis pose.
            # Synthetic panel pixels: no assumed camera-to-wall calibration.
            dx = round((x - 1200.0) * 0.29)
            dy = round((y - 370.0) * 0.15)
            quad = np.array([[210, 61], [436, 74], [417, 291], [205, 271]], np.float32)
            quad[:, 0] += dx + int(8 * math.sin(n * 0.8))
            quad[:, 1] += dy + int(6 * math.cos(n * 0.5))
            im = cv2.warpPerspective(
                self.image,
                cv2.getPerspectiveTransform(self.board, quad),
                (640, 360),
                borderValue=190,
            )
            if not visible:
                if self.mode == "opaque":
                    im.fill(221)
                else:
                    cv2.rectangle(im, (150 + dx, 75 + dy), (467 + dx, 246 + dy), 255, -1)
            kernel = np.ones((1, 3), np.float32) / 3
            frame = cv2.filter2D(im, -1, kernel)
            ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 81])
            assert ok
            pixels = cv2.imdecode(data, cv2.IMREAD_COLOR)
            assert pixels.shape == (360, 640, 3)
            if self.out is not None and (
                n == 1 or (n == 2 and self.mode == "late") or (self.retrying and visible)
            ):
                label = (
                    "recovered"
                    if self.retrying
                    else ("opaque" if self.mode == "opaque" else ("clear" if visible else "glare"))
                )
                name = self.out / f"z{self.w.zone}-{label}.jpg"
                if not name.exists():
                    name.write_bytes(data.tobytes())
            self.clear += int(visible)
            self.glare += int(not visible)
            # Closing the vote releases a pending reader, possibly on the
            # same simulated millisecond. That response is never a new vote.
            closed = int(self.crossed is not None and not self.retrying)
            self.votes.append([n, v.exposure_ns, int(self.retrying), int(visible), x, y, a, closed])
            yield NS(seq=n, bgr=pixels, exposure_ns=v.exposure_ns)


def probe(z, lag, phase, mode, missing=0, view="outside", *, ledger=None, folder=None, route=None):
    w = Continuous(CODE, dock=2080, zone=z, mode=mode)
    resumed = {}
    if route is not None:
        assert route.flyby and mode == "late" and route.points[0] == w.route.points[0]
        w.route = route
    if view != "outside":
        w.cfg.turntable_view = NS(x=0.0, z=124.0 if view == "valid" else 60.0, r=135.0)
    with laboratory(w, lag=lag, phase=phase) as l:
        w.bind(l)
        w.qr = ImageLane(w, mode, folder)
        l.qr_block = missing
        qr = w.route.points[1]
        flew = w.arrive(w.drive.launch_leg, True)
        assert 400 <= w.qr.approach <= 450 and w.qr.crossed - w.qr.wake > 700
        assert not w.decoder and not w.drive.active
        abort_ms = unadjusted = rest = displacement = 0
        ax = ay = sx = sy = ""
        if mode == "early":
            assert flew and not l.abort and not w.rescan and not l.nudges and not w.qr.retries
            assert l.starts == 1 and l.data[31] == len(w.route.flyby.segments) - 1
            assert w.qr.published[-1][0] < w.qr.crossed and w.qr.engine.code.latched
        else:
            assert not flew and l.abort and w.rescan and not w.qr.engine.code.latched
            assert l.abort[0] == w.qr.crossed and 0.235 < l.abort[2] < 0.315
            assert l.stopped and l.stopped[2] < 0.003
            abort_ms = l.stopped[0] - l.abort[0]
            assert 0 < abort_ms <= 240
            ax, ay = l.abort[1][:2]
            sx, sy = l.stopped[1][:2]
            displacement = math.hypot(sx - ax, sy - ay)
            assert displacement > 0
            unadjusted = math.dist(qr[:2], l.stopped[1][:2])
            rest = math.dist(qr[:2], l.braked[1][:2])
            assert l.nudges == int(unadjusted > 55) and rest <= 55
            if missing and (route is None or unadjusted > 55.0):
                assert l.nudges and rest < 2.0
        if mode == "opaque":
            try:
                w.scan()
            except TimeoutError:
                assert (
                    l.starts == 1 and not w.qr.engine.code.latched and stationary(w.drive.check())
                )
            else:
                raise AssertionError("opaque board vote")
        else:
            assert w.scan().raw_code == CODE
            assert len([c for _, c in w.qr.published if c.latched]) == 1
            if not flew:
                assert w.qr.published[-1][0] > l.braked[0]
                leg = w.resume_raw(w.route.legs[1])
                if route is not None:
                    from hashlib import sha256
                    from grid32 import encode, sp

                    for part in leg.segments:
                        sp.certify(route.field, part.curve)
                    resumed["resumed_wire"] = sha256(
                        encode([leg], w.drive.transform)[0]
                    ).hexdigest()
                w.arrive(leg, False)
                if route is not None:
                    resumed.update(max_x_mm=l.data[52], min_z_mm=l.data[53])
                assert l.starts == 2
            assert max(w.dist) < 4.0
            s = w.drive.check()
            assert stationary(s) and all(ready(s, k) for k in "zxr")
            if view == "valid":
                assert w.prepared and l.data[32] > 0 and abs(s["r_cdeg"] - 13500) <= 30
            else:
                assert not l.data[32] and s["r_cdeg"] == 9000
        assert w.qr.stationary_retries == int(not flew) and not l.data[60]
        assert (
            l.data[50] >= 5.0 - 1e-8
            and l.data[51] >= 8.0
            and l.data[52] <= 5
            and l.data[53] >= w.cfg.r_safe_z
        )
        published = next((c.exposure_ns for _, c in w.qr.published if c.latched), 0)
        if ledger is not None:
            ledger.append([q + [int(q[1] == published)] for q in w.qr.votes])
        return dict(
            **resumed,
            clear=w.qr.clear,
            obscured=w.qr.glare,
            latched_ns=published,
            zone=z,
            lag_ms=lag,
            phase_ms=phase,
            mode=mode,
            blank_ms=missing,
            view=view,
            wake_mm=w.qr.approach,
            lead_ms=w.qr.crossed - w.qr.wake,
            starts=l.starts,
            stop_ms=abort_ms,
            qr_x_mm=qr[0],
            qr_y_mm=qr[1],
            abort_x_mm=ax,
            abort_y_mm=ay,
            stopped_x_mm=sx,
            stopped_y_mm=sy,
            brake_displacement_mm=displacement,
            initial_error_mm=unadjusted,
            after_nudge_mm=rest,
            nudges=l.nudges,
            retry=w.qr.retries,
            continued=int(bool(w.dist)),
            prep_ticks=int(l.data[32]),
            raw_error_mm=max(w.dist, default=0),
            min_gap_mm=l.data[50],
            outside_mm=l.data[51],
        )


def run(folder, workers=4):
    import rescan32

    close_during_decode()
    ledger = []

    def record(*a, **kw):
        return probe(*a, **kw, ledger=ledger, folder=folder)

    rows = [record(*case) for case in product((1, 2), (20, 40, 60, 65), (1, 10), ("early", "late"))]
    for z in (1, 2):
        rows.append(record(z, 60, 10, "late", 80))
        rows.append(record(z, 40, 5, "opaque"))
        rows.append(record(z, 40, 5, "early", view="valid"))
        rows.append(record(z, 40, 5, "early", view="low"))
    with (folder / "exposures.csv").open("w", encoding="utf-8", newline="") as out:
        wr = csv.writer(out)
        wr.writerow("case seq exposure_ns retry clear x_mm y_mm yaw_rad closed latch".split())
        for i, run in enumerate(ledger):
            wr.writerows([i, *q] for q in run)
    with (folder / "flyby.csv").open("w", encoding="utf-8", newline="") as out:
        wr = csv.DictWriter(out, fieldnames=rows[0])
        wr.writeheader()
        wr.writerows(rows)

    def span(k):
        a = [r[k] for r in rows if r[k]]
        return [min(a), max(a)]

    return dict(
        obstacles=rescan32.run(folder, workers),
        images=sum(map(len, ledger)),
        visible=sum(r["clear"] for r in rows),
        cases=len(rows),
        early=sum(r["mode"] == "early" for r in rows),
        recovered=sum(r["mode"] == "late" for r in rows),
        opaque=2,
        adjusted=sum(r["nudges"] for r in rows),
        stale_decode_rejected=True,
        valid_prestage=2,
        low_view_rejected=2,
        wake_mm=span("wake_mm"),
        stop_ms=span("stop_ms"),
        stop_mm=span("initial_error_mm"),
        brake_displacement_mm=span("brake_displacement_mm"),
        max_raw_mm=span("raw_error_mm")[1],
        gap_mm=span("min_gap_mm")[0],
        outside_mm=span("outside_mm")[0],
    )
