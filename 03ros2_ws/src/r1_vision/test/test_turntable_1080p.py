"""Off-board R1 turntable acceptance at the native 1920 × 1080 resolution."""
from dataclasses import replace
import json
import math
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_vision import turntable_detect as tt


CENTER = (764, 469)
REF = {"turntable": dict(ref_x_px=764.1, ref_y_px=469.3, reference_radius_px=537.3)}
R1 = dict(hue_bands=[[1, -15, 12], [2, 14, 36], [4, 40, 80], [3, 85, 140]],
          thresholds=dict(chroma_min=23.5, sat_blue_min=130., chroma_black_max=45.))
QIMING = {"colors": [{"color_id": i, "ranges": [{"lower": [low, 100, 60],
                                                   "upper": [high, 255, 255]}]}
                      for i, low, high in [(1, 0, 9), (2, 15, 36), (3, 90, 136), (4, 40, 80)]]}
PAINT = {1: (24, 32, 212), 2: (22, 212, 242), 3: (212, 55, 26), 4: (30, 159, 24)}


def scene(ids=(), center=CENTER, radius=537, *, glare=False, contrast=7., noise=1.,
          seed=2, fixtures=True, slots=True, jpeg=False):
    """Actual circle extends above the upper image edge. No 720p intermediate."""
    x, y = center
    yy, xx = np.ogrid[:1080, :1920]
    level = 224. + yy*.004 - xx*.003
    if noise:
        level = level + np.random.default_rng(seed).normal(0., noise, (1080, 1920))
    if radius:
        inside = (xx-x)**2+(yy-y)**2 <= radius**2
        if glare:
            # A specular patch across the right rim conceals an 8 degree arc.
            inside &= ~((xx > x+400) & (np.abs(yy-y) <= (xx-x)*math.tan(math.radians(4))))
        level += contrast*inside
    frame = cv2.cvtColor(level.astype(np.uint8), cv2.COLOR_GRAY2BGR)
    for i, deg in enumerate((15., 135., 255.)):
        a = math.radians(deg)
        p = (round(x+306*math.cos(a)), round(y+306*math.sin(a)))
        if slots:
            cv2.circle(frame, p, 97, (35,)*3, 4, cv2.LINE_AA)
        if i < len(ids):
            r = (65, 86, 105)[i]
            color = PAINT[ids[i]]
            cv2.circle(frame, (p[0], p[1]+13), r, tuple(int(c*.70) for c in color), -1, cv2.LINE_AA)
            cv2.circle(frame, p, r, color, -1, cv2.LINE_AA)
            cv2.ellipse(frame, p, (r-10, r-10), 0, 185, 225, (235,)*3, 3, cv2.LINE_AA)
    if fixtures:
        cv2.line(frame, (1665, 0), (1600, 1080), (145, 46, 15), 61)
        cv2.line(frame, (35, 180), (334, 436), (249,)*3, 54)
        cv2.rectangle(frame, (24, 0), (178, 808), (246,)*3, -1)
        cv2.rectangle(frame, (436, 915), (1077, 1079), (26,)*3, -1)
        for j in range(9):
            cv2.ellipse(frame, (493+j*68, 985), (30, 124), 26, 0, 360, (40,)*3, -1)
        if glare:
            cv2.rectangle(frame, (0, 0), (441, 181), (252,)*3, -1)
            cv2.rectangle(frame, (0, 754), (400, 1080), (252,)*3, -1)
    if jpeg:
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        assert ok
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    assert frame.shape == (1080, 1920, 3)
    return frame


def detector(prior=REF, colors=R1, **kw):
    obj, error = tt.make_detector(station_document=prior, color_document=colors, **kw)
    assert not error
    return obj


def negative(kind, seed=23):
    if kind == "black":
        return np.zeros((1080, 1920, 3), np.uint8)
    if kind == "white":
        return np.full((1080, 1920, 3), 253, np.uint8)
    if kind == "dense":
        # Pathological high-frequency texture can keep Hough busy for
        # longer than an entire station camera heartbeat on its own.
        gray = np.random.default_rng(seed).integers(40, 255, (1080, 1920), dtype=np.uint8)
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if kind == "oversize":
        return scene(radius=778, slots=False, seed=seed, contrast=19)
    if kind == "three_only":
        return scene((1, 3, 4), radius=0, slots=False, seed=seed)
    image = scene(radius=0, slots=False, fixtures=kind == "clutter", noise=3., seed=seed)
    if kind == "rings":
        for j, x in enumerate((466, 960, 1454)):
            for radius in (91, 126, 165, 207):
                cv2.circle(image, (x, 526), radius, PAINT[j+1], 12, cv2.LINE_AA)
    elif kind == "clutter":
        cv2.line(image, (812, 0), (652, 1080), (148, 41, 9), 64)
        cv2.rectangle(image, (1180, 77), (1285, 792), (239,)*3, -1)
        cv2.ellipse(image, (262, 521), (482, 484), 0, -35, 32, (57,)*3, 4)
    else:
        assert kind == "texture"
    return image


def assert_hit(hit, center=CENTER, radius=537, tolerance=2.):
    assert hit.detected, hit.detail
    assert math.dist((hit.center_x_px, hit.center_y_px), center) <= tolerance, hit
    assert abs(hit.radius_px-radius) <= tolerance and hit.fit_rms_px <= 4.
    assert hit.plate_ratio >= .58 and hit.confidence >= .70 and hit.rim_ratio >= .30


def assert_miss(hit):
    assert not hit.detected and not hit.stable, hit
    assert (hit.center_x_px, hit.center_y_px, hit.radius_px) == (0., 0., 0.)
    assert not hit.material_centers_px and hit.confidence == 0.
    assert tt.result_to_state(hit)["fit_rms_px"] is None


@pytest.mark.parametrize("ids", [(), (1,), (4, 2), (1, 3, 4), (1, 2, 3)])
@pytest.mark.parametrize("radius", [537, 541])
def test_native_prior_then_five_fresh_stable_frames(ids, radius, monkeypatch):
    d = detector()
    def forbidden(*a, **kw):
        pytest.fail("near a valid reference, no Hough or material seed is needed")
    monkeypatch.setattr(cv2, "HoughCircles", forbidden)
    monkeypatch.setattr(d.material_seeder, "detect", forbidden)
    remap = cv2.remap
    def native(src, mx, my, *args, **kwargs):
        assert src.shape == (1080, 1920, 3)
        assert mx.shape == my.shape and mx.shape[0] == 180
        return remap(src, mx, my, *args, **kwargs)
    monkeypatch.setattr(cv2, "remap", native)
    for seq in range(7):
        result = tt.detect_frame(d, scene(ids, radius=radius, seed=seq))
        assert_hit(result, radius=radius)
        assert result.tracking_mode == ("local" if seq else "prior")
        assert result.stable == (seq >= 2)


@pytest.mark.parametrize("dx,dy", [(100, 0), (-100, 0), (0, 160), (0, -160), (220, 0),
                                    (-220, 0), (185, -94), (-156, 105)])
def test_shifted_reacquisition_and_local(dx, dy):
    center = (CENTER[0]+dx, CENTER[1]+dy)
    d = detector()
    for i in range(4):
        result = d.detect(scene(center=center, seed=i))
        assert_hit(result, center)
        if i:
            assert result.tracking_mode == "local"
    assert result.stable


def test_clipped_bilateral_arc_after_eight_degree_glare():
    d = detector()
    for j in range(3):
        hit = d.detect(scene(glare=True, seed=2+j))
        assert_hit(hit)
        assert hit.dual_arc and 55 <= hit.visible_arc_deg < 75
        assert hit.arc_total_deg >= 125 and hit.arc_span_deg >= 135 and hit.fit_rms_px <= 3.2
    assert hit.stable


def test_arc_lengths_exclude_isolated_runs_and_wrap_at_zero():
    a = np.deg2rad(np.r_[np.arange(-30, 30, 2), np.arange(140, 206, 2), 77., 79., 244., 245.])
    assert tt._arc_coverage(a) == pytest.approx((66., 126., 236.))
    assert tt._longest_contiguous_arc_deg(a) == pytest.approx(66.)
    sparse = np.deg2rad(np.arange(0., 360., 14.))
    assert tt._arc_coverage(sparse)[1] == 0.


@pytest.mark.parametrize("kind", ["white", "black", "texture", "rings", "clutter", "oversize", "three_only"])
@pytest.mark.parametrize("prior", [{}, REF])
def test_strict_negative(kind, prior):
    d = detector(prior)
    for i in range(3):
        assert_miss(d.detect(negative(kind, seed=23+i)))
        assert d.seed is None and not d.samples


@pytest.mark.parametrize("colors", [R1, QIMING, {}, {"hue_bands": [["bad"]], "colors": [{}]}])
def test_three_material_needs_native_outer_circle(colors, monkeypatch):
    d = detector({}, colors)
    ids = (1, 3, 4)
    blank = negative("three_only")
    assert d.material_seeder.detect(blank).detected
    assert_miss(d.detect(blank))
    d.reset()
    monkeypatch.setattr(d, "_coarse_candidates", lambda *a, **kw: pytest.fail("unneeded Hough"))
    first = d.detect(scene(ids))
    assert first.tracking_mode == "three_material" and len(first.material_centers_px) == 3
    assert_hit(first)
    assert not first.stable and len(d.samples) == 1
    second = d.detect(scene(ids, seed=3))
    assert second.stable and second.tracking_mode == "local" and len(d.samples) == 2


@pytest.mark.parametrize("colors", [R1, QIMING])
@pytest.mark.parametrize("ids", [(), (4,), (2, 3)])
def test_missing_materials_use_real_rim(colors, ids):
    d = detector({}, colors)
    im = scene(ids)
    assert not d.material_seeder.detect(im).detected
    result = d.detect(im)
    assert_hit(result)
    assert result.tracking_mode == "hough" or result.tracking_mode.startswith("retry_")


def test_r1_red_wrap_chroma_black_and_blue_split():
    hsv = np.array([[(177, 220, 220), (29, 231, 228), (111, 222, 186), (58, 230, 180),
                     (0, 12, 39), (108, 82, 180), (0, 12, 250)]], np.uint8)
    masks = tt.make_all_color_masks(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), R1)
    assert sorted(masks) == [1, 2, 3, 4, 5, 6]
    for cid, mask in masks.items():
        assert np.flatnonzero(mask).tolist() == [cid-1]


def test_throttle_and_explicit_disable(monkeypatch):
    seed = tt.default_seed_document()
    seed["detection"]["retry_interval_frames"] = 3
    d = detector({}, seed_document=seed)
    calls = []
    original = d.material_seeder.detect
    monkeypatch.setattr(d.material_seeder, "detect", lambda image: calls.append(1) or original(image))
    im = negative("white")
    for _ in range(7):
        assert_miss(d.detect(im))
    assert len(calls) == 3
    seed["enabled"] = False
    d = detector({}, seed_document=seed)
    assert d.material_seeder is None
    assert_hit(d.detect(scene((1, 2, 3))))


@pytest.mark.parametrize("prior", [REF, {}])
def test_extreme_texture_rejected_before_uninterruptible_vote(monkeypatch, prior):
    d = detector(prior)
    monkeypatch.setattr(cv2, "HoughCircles", lambda *a, **kw: pytest.fail("unbounded vote"))
    miss = d.detect(negative("dense"))
    assert_miss(miss)
    assert "密集边缘" in miss.detail
    assert not d.seed and not d.samples


def test_time_budget_prevents_extra_hough_and_resets_next_frame(monkeypatch):
    d = detector()
    t = [0.]
    monkeypatch.setattr(tt, "time", NS(perf_counter=lambda: t[0]))
    detect = d.material_seeder.detect
    def slow(im):
        t[0] += .080
        return detect(im)
    monkeypatch.setattr(d.material_seeder, "detect", slow)
    monkeypatch.setattr(cv2, "HoughCircles", lambda *a, **kw: pytest.fail("budget expired"))
    miss = d.detect(negative("white"))
    assert_miss(miss)
    assert "预算" in miss.detail
    assert_hit(d.detect(scene()))


def test_original_json_is_read_only(tmp_path, monkeypatch):
    doc = tt.default_document()
    doc["coarse_search"].update(minimum_radius_px=680., maximum_radius_px=815.)
    doc["stability"]["window_frames"] = 5
    original = json.dumps(doc).encode()
    path = tmp_path/"turntable_detector.json"
    path.write_bytes(original)
    prior = tmp_path/"station_align.json"
    prior.write_text(json.dumps(REF))
    monkeypatch.setattr(tt, "DEFAULT_STATION_PATH", prior)
    warnings = []
    d, err = tt.make_detector(tt.load_document(path), warn=warnings.append)
    assert not err and "680,815" in warnings[0] and "537.30" in warnings[0]
    assert d.material_seeder.config.reference_center_px == (764.1, 469.3)
    assert d.material_seeder.config.reference_radius_px == 537.3
    for i in range(5):
        result = d.detect(scene(seed=5+i, contrast=4.))
        assert_hit(result)
        assert result.stable == (i == 4)
        assert result.effective_radius_px == pytest.approx((.78*537.3, 1.22*537.3))
    assert path.read_bytes() == original and tt.load_document(path) == doc
    assert d._wide_bounds() == pytest.approx((.72*537.3, 1.28*537.3))
    assert detector({})._wide_bounds() == (320., 720.)


@pytest.mark.parametrize("value", [None, {}, "corrupt", {"turntable": []},
                                    {"turntable": dict(REF["turntable"], ref_x_px=float("nan"))},
                                    {"turntable": dict(REF["turntable"], reference_radius_px=0)}])
def test_invalid_or_missing_prior_is_silent(tmp_path, monkeypatch, value):
    path = tmp_path/"station_align.json"
    if value is not None:
        path.write_text(value if isinstance(value, str) else json.dumps(value))
    monkeypatch.setattr(tt, "DEFAULT_STATION_PATH", path)
    d, err = tt.make_detector(warn=pytest.fail)
    assert d.prior is None and not err
    assert_hit(d.detect(scene()))


def locked():
    d = detector()
    im = scene()
    for _ in range(3):
        hit = d.detect(im)
    assert hit.stable
    return d, im


def test_real_single_miss_then_recover_two_miss_then_flush():
    d, im = locked()
    before = d.seed, tuple(d.samples)
    gap = negative("black")
    assert_miss(d.detect(gap))
    assert d.miss_streak == 1 and (d.seed, tuple(d.samples)) == before
    recovered = d.detect(scene(seed=12))
    assert recovered.tracking_mode == "local" and recovered.stable and not d.miss_streak
    assert_miss(d.detect(gap))
    assert_miss(d.detect(gap))
    assert d.seed is None and not d.samples and not d.miss_streak
    assert_miss(d.detect(gap))
    assert not d.detect(im).stable
    d.reset()
    assert d.seed is None and not d.samples and not d.miss_streak


def test_legacy_unregistered_wide_track_also_recovers_on_one_miss():
    doc = tt.default_document()
    doc["coarse_search"].update(minimum_radius_px=680., maximum_radius_px=815.)
    d = detector({}, document=doc)
    im = scene()
    for _ in range(3):
        hit = d.detect(im)
    assert hit.stable
    assert_miss(d.detect(negative("black")))
    assert d.miss_streak == 1 and d._pending
    assert d.detect(im).stable
    d.reset()
    assert not d._pending


def test_global_jump_and_radius_discontinuity_drop_history(monkeypatch):
    d, im = locked()
    d._frames_since_global_recheck = 10
    prev = d.samples[-1]
    monkeypatch.setattr(d, "_refine_with_samples", lambda *a: (replace(prev, confidence=.71), ()))
    monkeypatch.setattr(d, "_reacquire", lambda image: replace(prev, center_x_px=prev.center_x_px+31.))
    assert_miss(d.detect(im))
    assert d.seed is None and not d.samples and not d.miss_streak
    d, im = locked()
    assert_miss(d.detect(negative("black")))
    assert_miss(d.detect(scene(radius=551)))
    assert d.seed is None and not d.samples and not d.miss_streak


def test_jump_reacquires_current_location_only():
    d, _ = locked()
    moved = scene(center=(984, 469))
    assert_miss(d.detect(moved))
    assert_miss(d.detect(moved))
    hit = d.detect(moved)
    assert_hit(hit, (984, 469))
    assert not hit.stable and len(d.samples) == 1


@pytest.fixture
def live_node(tmp_path, monkeypatch):
    import threading
    from r1_vision import vision_node as vn
    from r1_vision.features.turntable import TurntableFeature
    from r1_vision.ring_detect import RingCfg
    paths = {}
    for key in ("CONFIG", "COLOR", "STATION", "SEED"):
        k = "DEFAULT_"+key+"_PATH"
        path = tmp_path/getattr(tt, k).name
        monkeypatch.setattr(tt, k, path)
        paths[key] = path
    monkeypatch.setattr(tt, "CONFIG_DIR", tmp_path)
    paths["STATION"].write_text(json.dumps(REF))
    paths["COLOR"].write_text(json.dumps(R1))
    seed = tt.default_seed_document()
    seed["detection"]["retry_interval_frames"] = 7
    paths["SEED"].write_text(json.dumps(seed))
    doc = tt.default_document()
    doc["coarse_search"].update(minimum_radius_px=680., maximum_radius_px=815.)
    paths["CONFIG"].write_text(json.dumps(doc))
    history = {k: p.read_bytes() for k, p in paths.items()}
    n = object.__new__(vn.VisionNode)
    log = []
    n.get_logger = lambda: NS(warning=log.append, info=log.append)
    n._stack_profile = lambda: RingCfg()
    n._mode_lock = threading.Lock()
    n._station_qr = NS(activate=lambda enabled: None)
    n.ring_det, n.tracker = None, NS(_tracks=[])
    n._default_mode_flags = {}
    n._init_algorithms(lambda name: NS(value=False))
    n.camera = "r1"
    n._vision_mode = "idle"
    n.latest_frame = lambda: scene()
    monkeypatch.setattr(vn, "TurntableDetection", lambda: NS(header=NS()))
    feature = TurntableFeature(NS(node=lambda: n))
    return n, feature, paths, history, log


def test_camera_init_aux_reload_and_http_ros_contract(live_node):
    n, feature, paths, history, log = live_node
    entry = n._algo["turntable"]
    assert any("680,815" in s and "537.30" in s for s in log)
    original = entry["detector"]
    assert original.prior == (764.1, 469.3, 537.3)
    assert original.material_seeder.config.retry_interval_frames == 7
    assert "hue_bands" in original.material_seeder.color_config
    assert n.set_vision_mode("turntable", True)[0]
    sent = []
    n.pub_turntable = NS(publish=sent.append)
    for i in range(3):
        n._algo_tick(scene(seed=i), [], float(i), stamp=i)
    assert [m.header.stamp for m in sent] == [0, 1, 2]
    assert sent[0].tracking_mode == "prior" and sent[-1].stable
    state = feature.h_state({})
    assert state["detected"] and state["enabled"] and state["tracking_mode"] == "local"
    assert state["effective_radius_px"] == pytest.approx([.78*537.3, 1.22*537.3], abs=.001)
    assert state["center"]["x"] == pytest.approx(sent[-1].center_x_px, abs=.01)
    assert all(k in state for k in tt.empty_state("idle"))
    assert all(k in state["detail"] for k in ("local", "R[", "arc=", "rms=", "conf=", "ms"))
    json.dumps(state, allow_nan=False)
    assert {k: p.read_bytes() for k, p in paths.items()} == history
    n._algo_tick(negative("black"), [], 3., stamp=3)
    assert not sent[-1].detected and sent[-1].radius_px == 0 and sent[-1].fit_rms_px == 9999.
    assert not feature.h_state({})["stable"]
    assert entry["detector"].miss_streak == 1
    assert n.set_vision_mode("idle", True)[0]
    assert not entry["detector"].samples and not entry["detector"].miss_streak
    paths["STATION"].write_text(json.dumps({"turntable": dict(REF["turntable"], ref_x_px=801.)}))
    paths["COLOR"].write_text(json.dumps(QIMING))
    assert n.set_vision_mode("turntable", True)[0]
    assert entry["detector"].prior[0] == 801.
    assert "colors" in entry["detector"].material_seeder.color_config
    seed = tt.default_seed_document()
    seed["enabled"] = False
    paths["SEED"].write_text(json.dumps(seed))
    assert n.set_vision_mode("turntable", True)[0]
    assert entry["detector"].material_seeder is None


def test_operator_reset_only_writes_detector_defaults(live_node):
    n, feature, paths, history, _ = live_node
    assert feature.h_run({})["result"]["tracking_mode"] == "prior"
    assert paths["CONFIG"].read_bytes() == history["CONFIG"]
    feature.h_reset({})
    data = json.loads(paths["CONFIG"].read_bytes())
    assert data == tt.default_document() == tt.build_default_turntable_detector_document()
    assert data["stability"] == dict(window_frames=3, maximum_center_jitter_px=12., maximum_radius_jitter_px=8.)
    assert data["refinement"]["radial_search_half_width_px"] == 65.
    assert data["refinement"]["minimum_visible_arc_deg"] == 75.
    assert all(p.read_bytes() == history[k] for k, p in paths.items() if k != "CONFIG")


def test_far_seed_fast_path_is_confirmed_on_native_pixels():
    d = detector()
    im = scene((1, 2, 4), center=(984, 469))
    hit, debug = d.detect_with_debug(im)
    assert_hit(hit, (984, 469))
    assert hit.tracking_mode == "three_material" and not hit.stable
    assert len(hit.material_centers_px) == 3 and debug.detail == hit.detail
    assert d.detect(im).stable


@pytest.mark.parametrize("r", [537, 541])
def test_pale_mat_three_level_step_and_thin_slots(r):
    d = detector()
    for j in range(3):
        hit = d.detect(scene(radius=r, contrast=3., seed=4+j))
        assert_hit(hit, radius=r)
    assert hit.stable


# R2. Native BGR simulation of the clipped, slotted empty plate.
CAM_CENTER = (912, 448)
CAM_RADIUS = 570
OFFSETS = (None, (0, 0), (-40, 0), (40, 0), (0, -40), (0, 40),
           (-140, 0), (140, 0), (0, -140), (0, 140))


def camera_plate(seed=55, *, gap=4, texture=2.6, step=14, full_texture=False):
    """Three 3 px grooves, both tape strips, roller shadows and a white link."""
    rng = np.random.default_rng(seed)
    x, y = CAM_CENTER
    r = CAM_RADIUS
    frame = np.full((1080, 1920, 3), 205-step, np.uint8)
    cv2.circle(frame, (x, y), r, (205,)*3, -1, cv2.LINE_AA)
    for angle in (0, 120, 240):
        a = math.radians(angle)
        p = round(x+(r-110-97)*math.cos(a)), round(y+(r-110-97)*math.sin(a))
        cv2.circle(frame, p, 97, (25,)*3, 3, cv2.LINE_AA)
    for side, distance in [(1, gap), (-1, 8)]:
        edge = x+side*(r+distance)
        cv2.rectangle(frame, (edge, 0), (edge+side*40, 1079), (153, 94, 69), -1)
    cv2.rectangle(frame, (0, 0), (160, 850), (235,)*3, -1)
    cv2.line(frame, (35, 178), (484, 478), (244,)*3, 62, cv2.LINE_AA)
    cv2.rectangle(frame, (x-348, 904), (x+348, 1079), (16,)*3, -1)
    for j in range(10):
        cv2.ellipse(frame, (x-311+j*69, 997), (33, 118), 27, 0, 360, (41,)*3, -1, cv2.LINE_AA)
    # Spatially correlated mat texture plus independent sensor noise and JPEG blocks.
    grain = cv2.resize(rng.standard_normal((135, 240), dtype=np.float32), (1920, 1080))
    rug = (np.arange(1920) < 250) | (np.arange(1920) > 1710)
    noise = rng.standard_normal((1080, 1920), dtype=np.float32)*4.
    noise = noise + grain*(texture if full_texture else .18+texture*rug)
    frame = np.clip(frame.astype(np.int16)+np.rint(noise).astype(np.int16)[:, :, None],
                    0, 255).astype(np.uint8)
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 88])
    assert ok
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def camera_prior(offset):
    if offset is None:
        return {}
    return {"turntable": dict(ref_x_px=CAM_CENTER[0]+offset[0], ref_y_px=CAM_CENTER[1]+offset[1],
                              reference_radius_px=CAM_RADIUS)}


def camera_edges(frame):
    assert frame.shape == (1080, 1920, 3)
    small = tt.TurntableDetector._small_gray(frame, .25)
    assert small.shape == (270, 480)
    raw = cv2.GaussianBlur(small, (7, 7), 1.5)
    eq = cv2.createCLAHE(clipLimit=2., tileGridSize=(6, 4)).apply(small)
    eq = cv2.GaussianBlur(eq, (5, 5), 1.)
    return {"raw24": cv2.countNonZero(cv2.Canny(raw, 12, 24)),
            **{"clahe"+str(b): cv2.countNonZero(cv2.Canny(eq, b//2, b))
               for b in (15, 30, 40, 50, 60)}}


@pytest.fixture(scope="module", params=[(55, 4), (59, 8), (63, 12)])
def difficult_frame(request):
    seed, gap = request.param
    image = camera_plate(seed, gap=gap)
    edges = camera_edges(image)
    assert 7000 <= edges["clahe40"] <= 14000
    assert 7000 <= edges["clahe30"] <= 14000
    return image


@pytest.mark.parametrize("offset", OFFSETS)
def test_r2_clipped_plate_tape_grooves_and_roller(difficult_frame, offset):
    hit = tt.detect_frame(detector(camera_prior(offset)), difficult_frame)
    assert_hit(hit, CAM_CENTER, CAM_RADIUS)
    if offset == (0, 0):
        assert hit.tracking_mode == "prior"


def test_r2_tape_not_masked_and_wide_fit_keeps_real_rim(difficult_frame):
    d = detector(camera_prior((0, 0)))
    delta, valid = tt._rim_contrast(difficult_frame, *d.prior, 90)
    # 0° and 180° face tape just beyond the edge.
    assert all(valid[i] and delta[i] >= 1.75 for i in (0, 90))
    wide = replace(d.config, radial_search_half_width_px=120.)
    fit = d._refine(difficult_frame, d.prior, wide)
    assert_hit(fit, CAM_CENTER, CAM_RADIUS)


@pytest.mark.parametrize("dx,half", [(0, 65.), (0, 49.), (-100, 65.), (100, 65.)])
def test_r2_prior_tries_config_then_wide_then_recenter(monkeypatch, dx, half):
    d = detector(camera_prior((dx, 0)))
    d.config = replace(d.config, radial_search_half_width_px=half)
    refine, calls = d._refine, []

    def traced(frame, seed, config=None):
        calls.append((seed, (config or d.config).radial_search_half_width_px))
        return refine(frame, seed, config)

    monkeypatch.setattr(d, "_refine", traced)
    hit = d.detect(camera_plate())
    assert_hit(hit, CAM_CENTER, CAM_RADIUS)
    assert hit.tracking_mode == "prior"
    assert calls[0] == (d.prior, half)
    if dx == 0:
        assert len(calls) == 1
    else:
        assert calls[1] == (d.prior, 120.)
        assert len(calls) == 3 and calls[2][1] == half
        assert math.dist(calls[2][0][:2], CAM_CENTER) <= 2.


@pytest.mark.parametrize("texture", [2.6, 4.4, 5.0])
def test_r2_real_clahe_votes_under_density_load(monkeypatch, texture):
    image = camera_plate(texture=texture)
    edges = camera_edges(image)
    assert edges["clahe40"] > 6000
    votes, original = [], cv2.HoughCircles

    def trace(gray, *args, **kw):
        votes.append((gray.shape, kw["param1"]))
        return original(gray, *args, **kw)

    monkeypatch.setattr(cv2, "HoughCircles", trace)
    d = detector({})
    candidate, detail = d._retry(image, ())
    assert candidate and candidate.fit.retry_mode == "CLAHE", detail
    assert_hit(candidate.fit, CAM_CENTER, CAM_RADIUS)
    level = next(b for b in (40, 50, 60) if edges["clahe"+str(b)] <= 12000)
    assert votes[0] == ((270, 480), level)
    assert not d._dense_skips


def test_r2_dense_low_threshold_is_recoverable():
    image = camera_plate(texture=2., full_texture=True)
    edges = camera_edges(image)
    assert 18000 < edges["clahe30"] < 22000 and 6000 < edges["clahe40"] < 12000
    candidate, detail = detector({})._retry(image, ())
    assert candidate and candidate.fit.retry_mode == "CLAHE", detail
    assert_hit(candidate.fit, CAM_CENTER, CAM_RADIUS)


@pytest.mark.parametrize("offset", [-7, 0])
def test_r2_color_on_plate_and_rim_still_masks_the_ray(offset):
    image = camera_plate()
    x, y = CAM_CENTER
    k = x + CAM_RADIUS + offset
    image[y-8:y+9, k-1:k+2] = PAINT[3]
    _, valid = tt._rim_contrast(image, x, y, CAM_RADIUS, 90)
    assert not valid[0] and valid[90]


@pytest.mark.parametrize("outer", [0, 32, 64])
def test_r2_white_rim_against_dark_background(outer):
    frame = np.full((1080, 1920, 3), outer, np.uint8)
    cv2.circle(frame, (960, 540), 500, (205,)*3, -1, cv2.LINE_AA)
    assert int(frame[540, 1458, 0])-int(frame[540, 1462, 0]) > 60
    seed = (960, 540, 500)
    d = detector({})
    points, _ = d._sample_boundary_points(frame, seed)
    assert len(points) >= 175
    assert np.max(abs(np.linalg.norm(points-seed[:2], axis=1)-500)) < 2.
    assert tt._rim_support(frame, *seed, 90) > .95
    assert_hit(d._refine(frame, seed), seed[:2], seed[2])


@pytest.mark.parametrize("width", [2, 3, 4])
def test_r2_printed_groove_and_blur_shoulders_are_not_a_rim(width):
    image = np.full((1080, 1920, 3), 205, np.uint8)
    cv2.circle(image, (960, 540), 485, (15,)*3, width, cv2.LINE_AA)
    d = detector({})
    with pytest.raises(tt.TurntableDetectionError, match="有效圆弧点不足"):
        d._sample_boundary_points(image, (960, 540, 485))
    assert not d._refine(image, (960, 540, 485)).detected
    assert_miss(d.detect(image))


def fragmented_plate(width=18):
    image = np.full((1080, 1920, 3), 40, np.uint8)
    cv2.circle(image, (960, 540), 500, (205,)*3, -1, cv2.LINE_AA)
    # Saturated occluders interrupt both side arcs, one cut crosses 0°.
    for start, end in ((48, 132), (172, 188), (228, 314), (352, 370)):
        cv2.ellipse(image, (960, 540), (500, 500), 0, start, end, PAINT[3], width, cv2.LINE_AA)
    return image


def test_r2_four_short_segments_recover_stationary_plate():
    image = fragmented_plate()
    d = detector({"turntable": dict(ref_x_px=960, ref_y_px=540, reference_radius_px=500)})
    fit = d._refine(image, d.prior)
    assert_hit(fit, (960, 540), 500)
    assert fit.multi_arc and not fit.dual_arc and 30. <= fit.visible_arc_deg < 55.
    assert fit.arc_total_deg >= 130. and fit.arc_span_deg >= 180.
    assert fit.rim_ratio >= .45 and fit.plate_ratio >= .65 and fit.fit_rms_px <= 2.5
    for i in range(3):
        hit = d.detect(image)
        assert_hit(hit, (960, 540), 500)
        assert "多段弧" in hit.detail and hit.stable == (i == 2)


@pytest.mark.parametrize("bad", ["longest", "count", "total", "span", "rms", "support", "plate"])
def test_r2_multi_arc_needs_every_gate(monkeypatch, bad):
    d = detector({})
    image = fragmented_plate()
    metrics = dict(longest=38., count=4, total=148., span=270., rms=1.16, support=.87)
    if bad == "plate":
        cv2.circle(image, (960, 540), 280, (20,)*3, -1)
    else:
        metrics[bad] = dict(longest=29.9, count=2, total=129.9, span=179.9,
                            rms=2.51, support=.449)[bad]
    arcs = (metrics["longest"], 0., 0.), (metrics["total"], metrics["span"], metrics["count"])
    monkeypatch.setattr(tt, "_robust_circle",
                        lambda *args: ((960., 540., 500.), arcs, metrics["rms"], 12.))
    monkeypatch.setattr(tt, "_rim_support", lambda *args: metrics["support"])
    assert not d._refine(image, (960, 540, 500)).detected


def benchmark_r2(output, previous=None):
    """Time cold calls on ready BGR arrays. Run separately from pytest for repeatable load."""
    from pathlib import Path
    from time import perf_counter
    from benchmark_1080p import limit_to_two, write_csv

    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    print("Logical CPUs", limit_to_two())
    cv2.setNumThreads(2)
    detector().detect(scene())
    rows = []
    for i in range(18):
        gap = 4+i % 9
        frame = camera_plate(55+i, gap=gap)
        counts = camera_edges(frame)
        assert all(7000 <= counts[k] <= 14000 for k in ("clahe30", "clahe40"))
        for offset in OFFSETS:
            prior = camera_prior(offset)
            d = detector(prior)
            t0 = perf_counter()
            hit = tt.detect_frame(d, frame)
            elapsed = (perf_counter()-t0)*1000.
            assert_hit(hit, CAM_CENTER, CAM_RADIUS)
            old = ""
            if previous is not None:
                other, error = previous.make_detector(station_document=prior, color_document=R1)
                assert not error
                old = previous.detect_frame(other, frame).detected
            group = ("cold" if offset is None else "reference" if offset == (0, 0)
                     else "shift_"+str(max(map(abs, offset))))
            rows.append(dict(group=group, seed=55+i, right_gap_px=gap, **counts,
                             dx=offset[0] if offset else "", dy=offset[1] if offset else "",
                             previous_detected=old, detected=hit.detected, mode=hit.tracking_mode,
                             process_ms=round(hit.processing_ms, 5), elapsed_ms=round(elapsed, 5),
                             center_error_px=round(math.dist((hit.center_x_px, hit.center_y_px),
                                                             CAM_CENTER), 5),
                             radius_error_px=round(abs(hit.radius_px-CAM_RADIUS), 5),
                             longest_deg=round(hit.visible_arc_deg, 3), total_deg=round(hit.arc_total_deg, 3),
                             span_deg=round(hit.arc_span_deg, 3), rms_px=round(hit.fit_rms_px, 3),
                             rim_support=round(hit.rim_ratio, 4), confidence=round(hit.confidence, 4)))
    write_csv(output/"noisy_frames.csv", rows)
    summary = []
    for group in ("cold", "reference", "shift_40", "shift_140", "all"):
        part = [v for v in rows if group == "all" or v["group"] == group]
        values = [v["process_ms"] for v in part]
        item = dict(group=group, n=len(part), hits=sum(v["detected"] for v in part),
                    previous_hits=sum(v["previous_detected"] for v in part) if previous else "",
                    median_ms=round(float(np.median(values)), 3),
                    p95_ms=round(float(np.percentile(values, 95)), 3),
                    max_ms=round(max(values), 3),
                    max_error_px=max(v["center_error_px"] for v in part),
                    max_radius_error_px=max(v["radius_error_px"] for v in part))
        summary.append(item)
        print(item)
    write_csv(output/"noisy_performance.csv", summary)
    assert all(v["p95_ms"] < 70. and v["hits"] == v["n"] for v in summary)
