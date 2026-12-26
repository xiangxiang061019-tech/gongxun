"""Use the production callback and both real full-frame and ROI processing."""
from array import array
from types import SimpleNamespace as NS
import pytest
import math
from dataclasses import replace
import cv2
import numpy as np
from r1_vision import ring_detect as rd
from test_weak_rings import scene, gradients, CENTRES


def dim_frame(j, factor=.52):
    frame = scene(seed=31+j)
    x, y = (round(v) for v in CENTRES[0])
    patch = frame[y-200:y+200, x-200:x+200, 0].astype(np.float32)
    yy, xx = np.ogrid[-200:200, -200:200]
    # Defocused, shaded left target. Attenuate middle bands while retaining
    # part of the original rim for matching the measured gradient distribution.
    r = np.hypot(xx, yy)
    bg = 205. + .045 * xx
    condition = (r < 134.) & (r > 60.)
    patch = np.where(condition, bg + (patch-bg)*factor, patch)
    frame[y-200:y+200, x-200:x+200] = patch.astype(np.uint8)[..., None]
    return frame


def idle_node():
    from r1_vision.vision_node import VisionNode
    n = object.__new__(VisionNode)
    n._frames_in = n._frames_done = n._frames_skipped = n._decode_fail = 0
    n._min_interval = n._last_process = 0.
    n._vision_mode = "idle"
    n._run_materials = n._run_rings = False
    n._algo_enable = dict(turntable=False, pickup=False, stacked=False)
    n._preview_source = None
    return n


def test_no_idle_decode_preview_only_once(monkeypatch):
    n = idle_node()
    data = cv2.imencode(".jpg", dim_frame(0))[1].tobytes()
    decodes, original = [], cv2.imdecode

    def trace(*a):
        decodes.append(1)
        return original(*a)

    monkeypatch.setattr(cv2, "imdecode", trace)
    for buf in (data, bytearray(data), array("B", data)):
        for _ in range(30):
            n._on_image(NS(data=buf))
    buf[0] = 0  # A recycled ROS buffer cannot change the cached exposure.
    assert n._frames_in == n._frames_skipped == 90 and n._frames_done == 0
    assert not decodes and not n._last_process
    preview = n.latest_frame()
    assert preview.shape == (1080, 1920, 3)
    preview[:] = 0
    assert n.latest_frame().any() and len(decodes) == 1
    n._on_image(NS(data=b"badjpeg"))
    assert len(decodes) == 1
    assert n.latest_frame() is None and len(decodes) == 2
    n._on_image(NS(data=b""))
    assert n.latest_frame() is None and n._decode_fail == 1


@pytest.mark.parametrize("flag", ["materials", "rings", "turntable", "pickup", "stacked"])
def test_each_detector_wakes_decode(monkeypatch, flag):
    n = idle_node()
    n._on_image(NS(data=b"idle"))
    if flag in n._algo_enable:
        n._algo_enable[flag] = True
    else:
        setattr(n, "_run_"+flag, True)

    class Decoded(Exception):
        pass

    def trace(buf, mode):
        assert buf.tobytes() == b"active" and mode == cv2.IMREAD_COLOR
        raise Decoded

    monkeypatch.setattr(cv2, "imdecode", trace)
    with pytest.raises(Decoded):
        n._on_image(NS(data=b"active"))


def sequence(detector, frames, scope):
    if scope == "roi":
        assert detector.detect(frames[0]).detected
        detector._samples.clear()
    results = []
    for frame in frames:
        if scope == "full":
            detector._roi = None
        hit = detector.detect(frame)
        assert hit.scope == scope
        samples = detector._samples
        jitter = max((math.dist(pt, mid) for s in samples for pt, mid in
                      zip(s["centers"], hit.centers_px)), default=0.)
        results.append((samples[-1]["confidence"] if samples else 0., jitter,
                        hit.stable, hit.process_ms, len(samples)))
    return results


@pytest.mark.parametrize("scope", ["full", "roi"])
def test_left_shaded_sequence(scope, monkeypatch):
    frames = [dim_frame(j, .50+.02*(j % 4)) for j in range(12)]
    left, _, right = gradients(frames[0])
    assert 60 <= left[0] <= 72 and 85 <= left[1] <= 106 and 154 < right[0] < 175
    cfg = rd.RingCfg()
    calls = []
    original = cv2.createCLAHE

    def trace(*args, **kwargs):
        calls.append(kwargs)
        return original(*args, **kwargs)

    monkeypatch.setattr(cv2, "createCLAHE", trace)
    results = sequence(rd.RingStationDetector(cfg), frames, scope)
    assert len(calls) == 12 + (scope == "roi")
    assert all(kw == dict(clipLimit=2., tileGridSize=(6, 4)) for kw in calls)
    for i, (confidence, jitter, stable, _, count) in enumerate(results, 1):
        assert confidence >= cfg.minimum_confidence >= .90
        assert jitter <= cfg.maximum_center_jitter_px <= 1.5
        assert count == min(i, cfg.stable_frame_count)
        assert stable == (i >= cfg.stable_frame_count)
    print(scope, "min conf=%.4f max jitter=%.4f median ms=%.3f" % (
        min(x[0] for x in results), max(x[1] for x in results), np.median([x[3] for x in results])))


def test_weak_retries_are_independent_and_have_no_partial(monkeypatch):
    calls = []
    fn = rd._raw_detection

    def trace(im, cfg, k, partial=None, **kw):
        calls.append((cfg.canny_low, cfg.canny_high))
        if kw.get("weak"):
            assert partial is None
        if cfg.canny_high == 100:
            return None
        return fn(im, cfg, k, partial, **kw)

    monkeypatch.setattr(rd, "_raw_detection", trace)
    d = rd.RingStationDetector(rd.RingCfg())
    result = d.detect(scene())
    assert result.detected and not result.stable and len(d._samples) == 1
    assert calls == [(60, 160), (35, 100), (20, 60)]


@pytest.mark.parametrize("kind", ["blank", "dense", "single", "pair"])
def test_loss_after_roi_lock(kind):
    d = rd.RingStationDetector(rd.RingCfg())
    for j in range(3):
        hit = d.detect(dim_frame(j))
    assert hit.stable
    noise = np.random.default_rng(269)
    frame = scene(count={"single": 1, "pair": 2}.get(kind, 0))
    if kind == "dense":
        frame = cv2.cvtColor(noise.integers(0, 256, frame.shape[:2], dtype=np.uint8),
                             cv2.COLOR_GRAY2BGR)
    if kind == "blank":
        frame.fill(132)
    for _ in range(3):
        hit = d.detect(frame)
        assert not hit.detected and not hit.stable and not d._samples
        assert hit.scope != "partial"


def test_configured_weak_pass_has_no_motion_cues_or_looser_limits(monkeypatch):
    cfg = replace(rd.RingCfg(), canny_low=20, canny_high=60,
                  reference_centers_px=CENTRES, minimum_confidence=.70,
                  maximum_center_jitter_px=3., maximum_affine_residual=.55,
                  image_to_station_affine=((.3335, 0.), (0., -.3335)))
    d = rd.RingStationDetector(cfg)
    assert (d.cfg.minimum_confidence, d.cfg.maximum_center_jitter_px,
            d.cfg.maximum_affine_residual) == (.9, 1.5, .35)
    def unexpected(*a):
        pytest.fail("weak partial processed")
    monkeypatch.setattr(rd, "_partial_middle", unexpected)
    hit = d.detect(scene(count=2))
    assert not hit.detected and not hit.rings and hit.scope != "partial"
