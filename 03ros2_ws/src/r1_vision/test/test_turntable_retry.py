"""1080p acquisitions through the real JPEG codec, plus retry boundary tests."""
import math
from dataclasses import replace

import cv2
import numpy as np
import pytest

from r1_vision import turntable_detect as tt
from test_turntable_range import disc_scene, legacy


CENTRES = {565: (905, 447), 480: (915, 490)}
OFFSET = (924., 444., 581.)


def camera_frame(radius, noise, seed, *, contrast=7, textured=True):
    frame = disc_scene(radius, CENTRES.get(radius, (0, 0)), noise=noise,
                       seed=seed, contrast=contrast)
    if textured:
        # Quantization alone can erase independent sensor noise. Include
        # faint, spatially correlated floor texture on either side of the disc.
        rng = np.random.default_rng(seed + 991)
        for side in (frame[:, :400], frame[:, -400:]):
            grain = rng.normal(0., 1.6, (135, 50)).astype(np.float32)
            grain = cv2.resize(grain, (400, 1080), interpolation=cv2.INTER_CUBIC)
            side[:] = np.clip(side + grain[:, :, None], 0, 255).astype(np.uint8)
    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
    assert ok
    return cv2.imdecode(jpeg, cv2.IMREAD_COLOR)


def densities(frame):
    small = tt.TurntableDetector._small_gray(frame, .25)
    eq = cv2.createCLAHE(clipLimit=2., tileGridSize=(6, 4)).apply(small)
    blur = cv2.GaussianBlur(eq, (5, 5), 1.)
    return tuple(cv2.countNonZero(cv2.Canny(blur, a, b))/blur.size
                 for a, b in ((7, 15), (15, 30)))


@pytest.mark.parametrize("radius", [565, 480])
@pytest.mark.parametrize("noise", [3.5, 4., 4.5, 5.])
def test_q85_acquire_and_track(radius, noise, monkeypatch):
    d, err = tt.make_detector(legacy())
    assert not err
    calls = []
    hough = cv2.HoughCircles

    def traced(image, *args, **kwargs):
        calls.append((kwargs["param1"], kwargs["param2"], kwargs["minRadius"]))
        return hough(image, *args, **kwargs)

    monkeypatch.setattr(cv2, "HoughCircles", traced)
    for i in range(6):
        frame = camera_frame(radius, noise, 8 + int(2*(noise-3.5)) + i)
        low, high = densities(frame)
        assert low > .14 and high <= .14
        obs = d.detect(frame)
        assert obs.detected and obs.confidence >= .70, obs.detail
        assert math.dist((obs.center_x_px, obs.center_y_px), CENTRES[radius]) < 3.
        assert abs(obs.radius_px-radius) < 3.
        if i == 0:
            assert any(30 <= p1 <= 40 and p2 == 26 for p1, p2, _ in calls)
            assert "宽半径" in obs.detail and "边缘过密" not in obs.detail
            if "宽半径CLAHE" in obs.detail:
                assert 30 <= calls[-1][0] <= 40 and calls[-1][2] == 60
            calls.clear()
        else:
            assert obs.tracking_mode == "local" and not calls
    assert obs.stable and (d.config.minimum_radius_px, d.config.maximum_radius_px) == (680, 815)


@pytest.mark.parametrize("noise", [3.5, 4., 4.5, 5.])
def test_no_disc_on_noisy_floor(noise):
    detector, _ = tt.make_detector(legacy())
    for seed in (9, 13, 20, 23):
        blank = camera_frame(0, noise, seed)
        assert densities(blank)[0] > .14
        assert not detector.detect(blank).detected
        assert detector.seed is None and not detector.samples
    # No texture. Exercise compression blocks without floor edges too.
    assert not detector.detect(camera_frame(0, noise, 9, textured=False)).detected


@pytest.mark.parametrize("low, high, enhanced", [
    (.12, None, (15., 22.)), (.121, .03, (30., 26.)), (.158, .074, (40., 26.)),
    (.16, .14, (40., 26.)), (.16, .141, None)])
def test_density_boundaries_and_independent_raw(monkeypatch, low, high, enhanced):
    d, _ = tt.make_detector(legacy())
    thresholds, settings = [], []

    def edges(gray, a, b):
        thresholds.append((a, b))
        density = {(7, 15): low, (15, 30): high}[a, b]
        out = np.zeros_like(gray)
        out.flat[:round(density*out.size)] = 255
        return out

    def no_seeds(frame, *, gray, config):
        assert config.maximum_candidates == 5
        if low > .12 or config.canny_threshold == 24:
            assert config.radial_search_half_width_px == 53.
        settings.append((config.canny_threshold, config.accumulator_threshold))
        return ()

    monkeypatch.setattr(cv2, "Canny", edges)
    monkeypatch.setattr(d, "_coarse_candidates", no_seeds)
    best, detail = d._retry(np.full((1080, 1920, 3), 225, np.uint8), ())
    assert best is None
    assert thresholds == ([(7, 15)] if high is None else [(7, 15), (15, 30)])
    raw = (24., 26.)
    assert settings == ([enhanced, raw, enhanced] if enhanced else [raw])
    assert detail.count("边缘过密") == (0 if enhanced else 2)


def raw_seed(frame, *, gray, config):
    return (OFFSET,) if config.canny_threshold == 24. else ()


SHORT = tt.CircleFit(False, 912.1, 447.6, 570.1, 70., 1.22, detail="可见外圆弧不足")


def test_rk_short_arc_reseeds_real_fit(monkeypatch):
    d, _ = tt.make_detector(legacy())
    frame = camera_frame(565, 4., 9, contrast=12)
    monkeypatch.setattr(d, "_coarse_candidates", raw_seed)
    refine, calls = d._refine_with_samples, []

    def replay_first(img, seed, search):
        calls.append(seed)
        assert search.radial_search_half_width_px == 53.
        if len(calls) == 1:
            return SHORT, np.empty((0, 2))
        return refine(img, seed, search)

    monkeypatch.setattr(d, "_refine_with_samples", replay_first)
    best, detail = d._retry(frame, ())
    assert calls == [OFFSET, (912.1, 447.6, 570.1)]
    assert best is not None and best.seed == calls[-1] and len(best.sample_points) >= 20, detail
    fit = best.fit
    assert fit.retry_mode == "宽半径原图" and fit.visible_arc_deg >= 100.
    assert math.dist((fit.center_x_px, fit.center_y_px), CENTRES[565]) < 3.
    assert abs(fit.radius_px-565) < 3.


@pytest.mark.parametrize("first, n", [
    (replace(SHORT, visible_arc_deg=49.9), 1), (replace(SHORT, visible_arc_deg=100.), 1),
    (replace(SHORT, fit_rms_px=3.01), 1), (replace(SHORT, radius_px=800.), 1),
    (replace(SHORT, center_x_px=921., center_y_px=444.), 1),
    (replace(SHORT, detail="边沿短弧"), 1),
    (replace(SHORT, visible_arc_deg=50., fit_rms_px=3., center_x_px=920., center_y_px=444.), 2)])
def test_recentre_limits_and_no_third_fit(monkeypatch, first, n):
    d, _ = tt.make_detector(legacy())
    calls = []

    def short_again(frame, seed, cfg):
        calls.append(seed)
        fit = first if len(calls) == 1 else replace(SHORT, center_x_px=906.)
        return fit, np.empty((0, 2))

    monkeypatch.setattr(d, "_coarse_candidates", raw_seed)
    monkeypatch.setattr(d, "_refine_with_samples", short_again)
    assert d._retry(np.full((1080, 1920, 3), 220, np.uint8), ())[0] is None
    assert len(calls) == n


@pytest.mark.parametrize("level, confidence", [(35, .95), (230, .699)])
def test_recentred_fit_must_still_pass_plate_check(monkeypatch, level, confidence):
    d, _ = tt.make_detector(legacy())
    calls = []

    def fake(frame, seed, cfg):
        calls.append(seed)
        recovered = tt.CircleFit(True, 905., 447., 565., 165., 1.2, confidence)
        return (SHORT if len(calls) == 1 else recovered), np.empty((0, 2))

    monkeypatch.setattr(d, "_coarse_candidates", raw_seed)
    monkeypatch.setattr(d, "_refine_with_samples", fake)
    result, detail = d._retry(np.full((1080, 1920, 3), level, np.uint8), ())
    assert len(calls) == 2 and result is None
    assert ("亮色盘面" if level == 35 else "置信度") in detail


@pytest.mark.parametrize("hit, count", [(0, 1), (4, 5), (5, 5)])
def test_fifth_seed_and_early_exit(monkeypatch, hit, count):
    d, _ = tt.make_detector(legacy())
    seeds = np.array([[[210+i*10, 111, 142] for i in range(6)]], np.float32)
    calls = []

    def circles(image, *args, **kwargs):
        return seeds if kwargs["param1"] == 24. else None

    def refine(frame, seed, cfg):
        calls.append(seed)
        ok = len(calls)-1 == hit
        fit = tt.CircleFit(True, 905., 446.6, 564.7, 135., 2.04, .743) if ok else tt.CircleFit(False)
        return fit, np.empty((0, 2))

    monkeypatch.setattr(cv2, "HoughCircles", circles)
    monkeypatch.setattr(d, "_refine_with_samples", refine)
    best, _ = d._retry(np.full((1080, 1920, 3), 222, np.uint8), ())
    assert len(calls) == count
    assert (best is not None) == (hit < 5)
