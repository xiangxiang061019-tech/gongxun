"""Uneven illumination at the observed camera scale. No target configuration edits."""
import json
import math
from dataclasses import replace

import pytest
from r1_vision import stacked_tops
import cv2
import numpy as np

from r1_vision import ring_detect as rd

CENTRES = ((503.8, 402.7), (955.5, 419.2), (1402.9, 433.6))


def scene(count=3, seed=7, shift=0, contrast=(38.5, 41., 74.5), radii=(142, 124, 106, 88, 70, 52)):
    # 150 mm pitch, 95 mm outer ring at 0.333 mm/px, 3 unequal illumination zones.
    frame = np.full((1080, 1920), 205, dtype=np.uint8)
    rng = np.random.default_rng(seed)
    for j, (u, v) in enumerate(CENTRES[:count]):
        x, y = round(u) + shift, round(v)
        ink = np.zeros((400, 400), np.uint8)
        for radius in radii:
            cv2.circle(ink, (200, 200), radius, 255, 4, cv2.LINE_AA)
        blurred = cv2.GaussianBlur(ink, (9, 9), (1.35, 1.55, .6)[j])
        yy, xx = np.ogrid[:400, :400]
        spot = np.exp(-((xx-200.)**2 + (yy-58.)**2)/110.)
        gain = contrast[j] + (19., 22., 17.)[j]*spot
        patch = (205. + .045*(xx-200.)) - gain*blurred/255.
        patch += rng.normal(0., .95, patch.shape)
        frame[y-200:y+200, x-200:x+200] = patch.astype(np.uint8)
    return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)


def gradients(frame):
    g = rd._blur(frame)
    magnitude = cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
    out = []
    for u, v in CENTRES:
        x, y = round(u), round(v)
        patch = magnitude[y-165:y+165, x-165:x+165]
        out.append((float(np.percentile(patch, 99)), float(patch.max())))
    return out


def test_three_rings_from_legacy_json_full_then_roi(tmp_path, monkeypatch):
    path = tmp_path/"ring_station.json"
    doc = rd._default_doc()
    doc["reference"].update(ring_centers_px=CENTRES, station_yaw_deg=1.97,
                            image_to_station_affine=[[.3335, 0], [0, -.3335]])
    original = json.dumps(doc).encode()
    path.write_bytes(original)
    cfg = rd.load_ring_cfg(path)
    assert (cfg.canny_low, cfg.canny_high) == (60, 160)
    frame = scene()
    scores = gradients(frame)
    for p99, high in scores[:2]:
        assert 60 < p99 < 72 and 86 < high < 106
    assert 154 < scores[2][0] < 175
    candidates = rd._cluster_observations(rd._extract_observations(frame, cfg, 1.5), cfg, 1.5)
    assert len(candidates) == 1 and math.dist(candidates[0].center, CENTRES[2]) < 1.
    assert rd._raw_detection(frame, cfg, 1.5) is None
    calls = []
    original_canny = cv2.Canny

    def trace(im, low, high):
        calls.append((im.shape, low, high))
        return original_canny(im, low, high)

    monkeypatch.setattr(cv2, "Canny", trace)
    detector = rd.RingStationDetector(cfg)
    for j in range(5):
        result = detector.detect(scene(seed=7+j))
        assert result.scope == ("full" if not j else "roi")
        assert result.detected and result.calibrated and len(result.rings) == 3
        assert result.stable == (j >= cfg.stable_frame_count-1)
        assert all(r.bands >= cfg.min_diameter_bands and r.support >= cfg.min_cluster_support
                   for r in result.rings)
        assert result.confidence >= cfg.minimum_confidence
        assert result.affine_residual <= cfg.maximum_affine_residual
        assert cfg.perspective_ratio_range[0] <= result.perspective_ratio <= cfg.perspective_ratio_range[1]
        assert abs(result.station_yaw_deg-1.97) < .12
        assert max(math.dist(a, b) for a, b in zip(result.centers_px, CENTRES)) < 1.
    assert [entry[1:] for entry in calls] == [(60, 160), (35, 100)] * 5
    assert calls[2][0][0] < 1080 and calls[2][0][1] < 1920
    assert path.read_bytes() == original and cfg.canny_high == 160


@pytest.mark.parametrize("kind", ["blank", "noise", "dense", "single", "pair", "few_bands"])
def test_missing_and_clutter_are_not_triples(kind):
    frame = scene(count={"single": 1, "pair": 2}.get(kind, 0))
    if kind == "few_bands":
        frame = scene(radii=(142,))
    if kind in ("noise", "dense"):
        g = np.random.default_rng(12).normal(130., 15. if kind == "noise" else 48., frame.shape[:2])
        frame = cv2.cvtColor(np.clip(g, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    detector = rd.RingStationDetector(rd.RingCfg())
    for _ in range(3):
        hit = detector.detect(frame)
        assert not hit.detected and not hit.stable and not hit.rings


@pytest.mark.parametrize("pair", [(60, 160), (20, 60), (15, 45)])
def test_no_retry_for_strong_hit_or_already_low_threshold(monkeypatch, pair):
    cfg = replace(rd.RingCfg(), canny_low=pair[0], canny_high=pair[1])
    frame = scene(contrast=(130., 130., 130.)) if pair[1] == 160 else scene(count=0)
    calls = []
    canny = cv2.Canny
    monkeypatch.setattr(cv2, "Canny", lambda im, lo, hi: calls.append((lo, hi)) or canny(im, lo, hi))
    hit = rd.RingStationDetector(cfg).detect(frame)
    assert hit.detected == (pair[1] == 160)
    assert calls == [pair]


def test_low_confidence_retries_once_and_only_one_stability_vote(monkeypatch):
    frame, cfg = scene(), rd.RingCfg()
    single = rd._raw_detection
    calls = []

    def sample(image, config, *a, **kw):
        calls.append(config.canny_high)
        result = single(image, replace(config, canny_low=20, canny_high=60), *a, **kw)
        if config.canny_high == 160:
            result["confidence"] = .89
        return result

    monkeypatch.setattr(rd, "_raw_detection", sample)
    d = rd.RingStationDetector(cfg)
    hit = d.detect(frame)
    assert calls == [160, 100] and hit.confidence > .9
    assert len(d._samples) == 1 and not hit.stable


@pytest.mark.parametrize("tight", [dict(minimum_confidence=1.0), dict(maximum_affine_residual=.002),
                                  dict(perspective_ratio_range=(.999, 1.001)),
                                  dict(min_cluster_support=40), dict(min_diameter_bands=20),
                                  dict(min_station_span_ratio=.8), dict(max_collinearity_error_ratio=.0001)])
def test_weak_recovery_does_not_override_rejection(tight):
    cfg = replace(rd.RingCfg(), **tight)
    d = rd.RingStationDetector(cfg)
    frame = scene()
    for _ in range(4):
        assert not d.detect(frame).stable


def test_jitter_and_roi_loss_force_new_confirmation():
    d = rd.RingStationDetector(rd.RingCfg())
    for dx in (0, 4, -4, 4):
        assert not d.detect(scene(shift=dx)).stable
    blank = scene(count=0)
    assert not d.detect(blank).stable
    assert d.detect(blank).scope == "full_fallback"
    for j in range(3):
        assert d.detect(scene()).stable == (j == 2)


def test_stacking_low_contrast_caps_with_merged_material_mask():
    # Cap and body both fall into the black HSV range, so mask alone cannot separate them.
    frame = np.full((600, 1100, 3), 220, np.uint8)
    for x in (220, 550, 880):
        cv2.rectangle(frame, (x-85, 210), (x+85, 390), (68,)*3, -1)
        cv2.circle(frame, (x, 300), 33, (42,)*3, -1, cv2.LINE_AA)
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 1.)
    assert not cv2.countNonZero(cv2.Canny(gray, 38, 112)[250:350, 500:600])
    hit = stacked_tops.top_triplet(frame, rd.RingCfg())
    assert hit and math.dist(hit["middle"], (550., 300.)) < 1.
    cv2.rectangle(frame, (465, 210), (635, 390), (68,)*3, -1)
    assert stacked_tops.top_triplet(frame, rd.RingCfg()) is None


def test_noise_cost_guard_precedes_contour_expansion(monkeypatch):
    def unexpected(*args):
        pytest.fail("uniform edge noise reached contour fitting")

    monkeypatch.setattr(cv2, "findContours", unexpected)
    frame = np.random.default_rng(8).integers(0, 256, (1080, 1920, 3), dtype=np.uint8)
    assert not rd.RingStationDetector(rd.RingCfg()).detect(frame).detected


def test_weak_pair_cannot_request_partial_motion():
    cfg = rd.RingCfg(reference_centers_px=CENTRES,
                     image_to_station_affine=((.3335, 0.), (0., -.3335)))
    pair = scene(count=2)
    d = rd.RingStationDetector(cfg)
    for _ in range(4):
        hit = d.detect(pair)
        assert not hit.detected and not hit.rings and hit.scope != "partial"


def test_weak_retry_keeps_competing_stacks_ambiguous():
    frame = np.full((840, 1100, 3), 220, np.uint8)
    for y in (230, 600):
        for x in (220, 550, 880):
            cv2.rectangle(frame, (x-85, y-90), (x+85, y+90), (68,)*3, -1)
            cv2.circle(frame, (x, y), 33, (42,)*3, -1, cv2.LINE_AA)
    assert stacked_tops.top_triplet(frame, rd.RingCfg()) is None
