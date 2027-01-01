"""Replay bundled real photographs separately from the CAD and MJPEG fixtures."""

from __future__ import annotations
import csv
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import cv2
import numpy as np

from r1_vision import color_lab as lab, stacked_detect
from r1_vision.optics_undistort import IDENTITY
from r1_vision.materials import measure_materials
from r1_vision.frustum import FeaturePlane
from r1_vision.turntable_detect import TurntableDetector, prepare
from r1_mission.calibration import Calibration
from r1_mission.settings import Paths

FIX = Path(__file__).resolve().parent / "fixtures"


def save_csv(output, rows):
    with output.open("w", newline="", encoding="utf8") as f:
        wr = csv.DictWriter(f, list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)


def photo(folder):
    init_ms = prepare()
    rows = []
    resize = cv2.resize

    def guarded(source, dsize, *args, **kw):
        assert not dsize or dsize[0] <= source.shape[1] and dsize[1] <= source.shape[0]
        return resize(source, dsize, *args, **kw)

    for ix in (1, 2):
        path = FIX / f"tt_live_fail{ix}.jpg"
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), 1)
        assert image.shape == (1080, 1920, 3)
        prior = None
        for width in (1920, 1280):
            bgr = image if width == 1920 else resize(image, (1280, 720), interpolation=cv2.INTER_AREA)
            for level in (1.0, 0.52, 0.36, 0.20, 0.13):
                example = cv2.convertScaleAbs(bgr, alpha=level)
                det = TurntableDetector(optics=IDENTITY)
                with patch.object(cv2, "resize", guarded):
                    hits = [det.detect(example) for _ in range(3)]
                p = hits[-1]
                assert all(h.detected for h in hits) and p.stable, (
                    ix,
                    width,
                    level,
                    [h.detail for h in hits],
                )
                k = width / 1920.0
                normalized = np.array(
                    [(p.center_x_px + 0.5) / k - 0.5, (p.center_y_px + 0.5) / k - 0.5, p.radius_px / k]
                )
                if prior is None:
                    prior = normalized.copy()
                delta = float(np.max(abs(normalized - prior)))
                rows.append(
                    dict(
                        source=path.name,
                        width=width,
                        intensity=level,
                        cx=p.center_x_px,
                        cy=p.center_y_px,
                        r=p.radius_px,
                        max_delta_ref_px=delta,
                        cold_ms=hits[0].processing_ms,
                        track_ms=p.processing_ms,
                        score=p.confidence,
                    )
                )
                if width == 1280 and level == 0.13:
                    shown = example.copy()
                    center = tuple(round(i) for i in (p.center_x_px, p.center_y_px))
                    cv2.circle(shown, center, round(p.radius_px), (25, 220, 253), 2, cv2.LINE_AA)
                    cv2.drawMarker(shown, center, (17, 178, 255), cv2.MARKER_CROSS, 30, 2, cv2.LINE_AA)
                    (folder / f"turntable-{ix}.jpg").write_bytes(
                        cv2.imencode(".jpg", shown)[1].tobytes()
                    )
        # Rebind the same instance with a calibrated prior and a new resolution.
        det = TurntableDetector(prior=tuple(prior), optics=IDENTITY)
        for frame in (image, bgr, image):
            with patch.object(cv2, "resize", guarded):
                hit = det.detect(frame)
            assert hit.detected and abs(det.prior[2] - prior[2] * frame.shape[1] / 1920) < 1e-6
    save_csv(folder / "turntable.csv", rows)
    return dict(
        photos=2,
        startup_ms=init_ms,
        max_cold_ms=max(r["cold_ms"] for r in rows),
        max_track_ms=max(r["track_ms"] for r in rows),
        conditions=len(rows),
        frames=3 * len(rows),
        mode_switches=4,
        worst_drift_full_px=max(r["max_delta_ref_px"] for r in rows),
    )


def dark():
    from indexed_sensor import H

    path = FIX / "dark_blue_1080p_case25.npz"
    assert (
        sha256(path.read_bytes()).hexdigest()
        == "471e0d9f9d970ca9a01049c047d4c365b19cbba8494f15ef69a5837b0bf16099"
    )
    with np.load(path, allow_pickle=False) as arr:
        raw, z = map(float, (arr["raw_z"], arr["z"]))
        plane = FeaturePlane(
            float(arr["eff"]) - raw + 6.0,
            float(arr["f"]),
            H + z - 134.0 - (raw - 6.0),
            (float(arr["u"]), float(arr["v"])),
            60.0,
        )
        hits = measure_materials(arr["frame"], plane=plane, optics=IDENTITY)
        assert len(hits) == 1 and hits[0].color_id == 3 and hits[0].top_circle
        return dict(source=path.name, color=hits[0].color_id, radius_px=float(hits[0].top_circle.radius))


def colors(folder):
    src = np.random.default_rng(7341)
    paths = Paths(folder / "online")
    target = paths.colors
    prior = lab._ACTIVE_PATH
    default = lab.configure(target)
    try:
        neutral = np.full((320, 677, 3), (34, 39, 44), np.uint8)
        gains = lab.white_gains(neutral)
        assert np.max(abs(gains - np.array((39 / 34, 1.0, 39 / 44)))) < 1.0e-6
        assert np.ptp(lab.white_balance(neutral)[0, 0]) <= 1
        dark_pair = np.array(
            [[18, 18, 18], [40, 38, 39], [66, 67, 70], [38, 13, 6], [55, 22, 8], [81, 20, 9]], "B"
        )
        assert default.classify(dark_pair)[0].tolist() == [5] * 3 + [3] * 3
        for gain in (True, False):
            frame = src.integers(0, 256, (360, 645, 3), dtype=np.uint8)
            for roi in (frame[:, 3:639], frame[:, ::2], frame[::-1, 1:]):
                view = default.labels(roi, normalize=gain)
                assert np.array_equal(view, default.classify(roi, normalize=gain)[0])
        # Select colour samples not classified as these IDs by factory tuning.
        palette = [
            (18, 47, 198),
            (23, 172, 230),
            (81, 20, 9),
            (64, 165, 45),
            (24, 24, 24),
            (215, 184, 122),
        ]
        card = np.full((420, 810, 3), 224, np.uint8)
        for i, bgr in enumerate(palette):
            card[155:265, 45 + 120 * i : 165 + 120 * i] = bgr
        bench = NS(cfg=NS(paths=paths), image=lambda: card)
        result = Calibration.color(bench, "calib_six", dict(rect=[45, 155, 720, 110]))
        assert [r["measured"] for r in result] == list(range(1, 7))
        assert lab.classifier().classify(palette)[0].tolist() == list(range(1, 7))
        events = []
        for color, op, patch_bgr in (
            (1, "calib_rect", (210, 80, 200)),
            (4, "calib_auto", (196, 120, 192)),
        ):
            card[10:90, 10:90] = patch_bgr
            old = lab.classifier()
            before = int(old.labels(card)[50, 50])
            assert before != color, (op, before)
            r = Calibration.color(bench, op, dict(color=color, rect=[18, 18, 64, 64]))
            now = lab.classifier()
            after = int(now.labels(card)[50, 50])
            samples = json.loads(target.read_text("utf8"))["lab"]["samples_bgr"][str(color)]
            assert old is not now and after == color == r["measured"] and len(samples) == r["count"]
            assert samples[-1] == list(patch_bgr)
            assert (
                int(lab.LabClassifier(json.loads(target.read_text("utf8"))).classify(patch_bgr)[0])
                == color
            )
            events.append(dict(operation=op, before=before, after=after, rows=len(samples)))
        saved = target.read_bytes()
        for bad in (dict(rect=[-1, 1, 50, 50], color=4), dict(rect=[2, 2, 16, 16], color=7)):
            try:
                Calibration.color(bench, "calib_rect", bad)
            except ValueError:
                pass
            else:
                raise AssertionError("invalid calibration committed")
            assert target.read_bytes() == saved
        return dict(
            online=events,
            auto_card=len(result),
            dark_pair=6,
            short_exposure_gain=gains.tolist(),
            native_vs_scalar=6,
            negative=2,
        )
    finally:
        lab.configure(prior)


def line_keys():
    pts = [(225, 300), (525, 300), (825, 300)]
    frame = np.full((600, 1024, 3), 228, np.uint8)
    for y in (208, 392):
        cv2.line(frame, (205, y), (840, y + 2), (18, 18, 18), 3)
    # Isolate the reference-line calculation and the spelling of returned keys.
    with patch.object(stacked_detect, "top_triplet", return_value=dict(centers=pts)):
        out = stacked_detect.calibrate([frame] * 4, None)
        assert out["frames"] == 4 and abs(out["top_angle_deg"] - out["bottom_angle_deg"]) < 1.0
    return out


def run(folder):
    root = Path(folder)
    root.mkdir(exist_ok=True, parents=True)
    return dict(photos=photo(root), dark_mjpeg=dark(), color=colors(root), line_keys=line_keys())
