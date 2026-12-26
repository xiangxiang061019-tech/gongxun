"""Reproducible 1080p disc, stand, tape and roller scenes. No camera required."""
import math

import cv2
import numpy as np
import pytest

from r1_vision import turntable_detect as tt


def disc_scene(radius=565, center=(906, 447), *, contrast=None, noise=1., seed=4, arc=False):
    h, w = 1080, 1920
    y, x = np.ogrid[:h, :w]
    level = 234. + y*.003 - x*.004
    if radius:
        inside = (x-center[0])**2+(y-center[1])**2 <= radius**2
        diff = contrast if contrast is not None else np.clip(4+(x-center[0]+160)*.024, 4., 19.)
        level += diff*inside
    if noise:
        level += np.random.default_rng(seed).normal(0., noise, (h, w))
    bgr = cv2.cvtColor(np.clip(level, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    if radius:
        for deg in (20, 140, 260):
            angle = math.radians(deg)
            p = tuple(round(v+radius*.54*t) for v, t in zip(center, (math.cos(angle), math.sin(angle))))
            cv2.circle(bgr, p, round(radius*.19), (26,)*3, 8, cv2.LINE_AA)
    cv2.rectangle(bgr, (18, 30), (237, 911), (252,)*3, -1)
    cv2.rectangle(bgr, (70, 476), (348, 571), (249,)*3, -1)
    cv2.line(bgr, (237, 280), (234, 480), (120,)*3, 5)
    cv2.ellipse(bgr, (485, 1100), (227, 117), -17, 0, 360, (22,)*3, -1)
    for t in range(8):
        cv2.ellipse(bgr, (298+43*t, 1055), (16, 64), 35, 0, 360, (56,)*3, -1)
    cv2.line(bgr, (1740, 0), (1690, 1080), (201, 56, 22), 50)
    if arc:
        cv2.ellipse(bgr, (210, 494), (504, 504), 0, -37, 38, (75,)*3, 4, cv2.LINE_AA)
    return bgr


def legacy():
    doc = tt.default_document()
    doc["coarse_search"].update(minimum_radius_px=680., maximum_radius_px=815.)
    return doc


@pytest.mark.parametrize("radius,center,contrast,arc", [
    (565, (906, 447), None, False), (565, (906, 447), 3, False),
    (565, (900, 540), 4, False), (480, (915, 490), 4, False),
    (480, (1030, 550), None, True), (565, (909, 520), None, True)])
def test_old_radius_fallback_and_tracking(tmp_path, monkeypatch, radius, center, contrast, arc):
    import json
    path = tmp_path/"turntable_detector.json"
    saved = json.dumps(legacy()).encode()
    path.write_bytes(saved)
    detector, error = tt.make_detector(tt.load_document(path))
    assert error is None
    original = detector.config
    calls = []
    hough = cv2.HoughCircles

    def scaled(image, *args, **kwargs):
        calls.append(image.shape)
        assert image.shape[1] <= 520
        return hough(image, *args, **kwargs)

    monkeypatch.setattr(cv2, "HoughCircles", scaled)
    for j in range(6):
        frame = disc_scene(radius, center, contrast=contrast, seed=4+j, arc=arc)
        result = tt.detect_frame(detector, frame)
        assert result.detected, result.detail
        assert "宽半径兜底命中" in result.detail and "配置[680,815]" in result.detail
        assert math.dist((result.center_x_px, result.center_y_px), center) < 3.
        assert abs(result.radius_px-radius) < 3.
        assert result.confidence >= .70 and result.visible_arc_deg >= 100.
        assert result.fit_rms_px <= 4.
        if j == 0:
            assert not result.stable
            if contrast is not None:
                assert "宽半径CLAHE" in result.detail
            print(radius, center, result.detail, "confidence", round(result.confidence, 3))
            calls.clear()
        else:
            assert result.tracking_mode == "local" and not calls
    assert result.stable and detector.config is original and path.read_bytes() == saved
    assert not detector.detect(np.full_like(frame, 230)).detected
    assert detector.seed is None and not detector.samples
    detector.reset()
    assert not detector.samples and detector.config is original


def test_default_and_primary_fast_path(monkeypatch):
    for doc in (tt.build_default_turntable_detector_document(), tt.default_document()):
        cfg = tt.config_from_document(doc)
        assert (cfg.minimum_radius_px, cfg.maximum_radius_px, cfg.image_scale,
                cfg.maximum_candidates) == (420., 680., .25, 8)
        assert tt.config_from_document(tt.document_from_config(cfg)) == cfg
    monkeypatch.setattr(cv2, "createCLAHE", lambda **kw: pytest.fail("extra CLAHE"))
    detector = tt.make_detector()[0]
    frame = disc_scene(480, (915, 490), contrast=24)
    assert detector.detect(frame).detected
    assert detector.detect(frame).tracking_mode == "local"


def test_weak_configured_radius_and_debug():
    frame = disc_scene(565, (906, 447), contrast=3)
    detector = tt.make_detector()[0]
    result = detector.detect(frame)
    assert result.detected and "CLAHE兜底命中" in result.detail
    old = tt.make_detector(legacy())[0]
    debug = old.inspect_frame(frame)
    assert debug.selected_index is not None and old.seed is None
    res, debug = old.detect_with_debug(frame)
    assert res.detected and "宽半径" in debug.detail
    assert old.detect_with_debug(frame)[0].tracking_mode == "local"


@pytest.mark.parametrize("kind", ["blank", "stand", "arc", "dark", "saturated"])
def test_no_plate_reject(kind):
    frame = disc_scene(0, arc=kind == "arc")
    if kind == "blank":
        frame[:] = 229
    if kind in ("dark", "saturated"):
        color = (44,)*3 if kind == "dark" else (225, 130, 15)
        cv2.circle(frame, (910, 547), 484, color, -1, cv2.LINE_AA)
    for doc in [legacy()] + ([tt.default_document()] if kind in ("blank", "stand", "arc") else []):
        detector = tt.make_detector(doc)[0]
        out = detector.detect(frame)
        assert not out.detected and not out.stable and detector.seed is None, out
        assert all(s in out.detail for s in ("主配置=", "CLAHE=", "宽半径原图=", "宽半径CLAHE="))
        assert "最优" in out.detail or "无有效拟合" in out.detail
        print(kind, out.detail)
