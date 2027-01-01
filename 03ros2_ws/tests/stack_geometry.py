"""200 deterministic holdouts, independent Brown camera renderer, no hardware.

Truth, turntable and servos are not used to compute calibration. The simulated
physical error includes an explicit distribution of residual release errors.
"""

import math
from itertools import permutations
from dataclasses import asdict
from types import SimpleNamespace as NS
import numpy as np
import cv2


from r1_vision.optics_undistort import Optics, planar_pose
from r1_vision.ring_detect import RingCfg, RingStationDetector
from r1_vision.stacked_tops import top_triplet
from r1_vision.materials import measure_materials
from r1_vision.frustum import FeaturePlane
from r1_vision.ring_detect import direct_axes
from r1_mission.geometry import Pose
from r1_mission.camera_ops_extrinsic import Fix, solve_extrinsic, register
from r1_mission.hand_eye import fit_ring_motion_scan, solve_from_scan_and_drop
from r1_mission.drop_calibration import measure_parallax
from r1_mission.ring_assist import RingTarget
from r1_mission.stations import stack_paper

from r1_mission.geometry import body_target
from functools import lru_cache


@lru_cache(maxsize=1)
def arena():
    # Isolated arm bench, a flat print directly on the bench. The parent
    # optical holdouts extend over the competition station boundary. This
    # fixture permits no departure from the physical bench or yaw rotation.
    class Bench:
        def visible(self, a, b, yaw, margin):
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            return all(
                145 * c + 140 * s + margin < x < 2400 - 145 * c - 140 * s - margin
                and 145 * s + 140 * c + margin < y < 2400 - 145 * s - 140 * c - margin
                for x, y in (a, b)
            )

    return Bench(), Pose(1.2, 2.09, math.pi)


SIZE = (1920, 1080)
K = np.array([[970.0, 0, 949.3], [0, 961.0, 527.2], [0, 0, 1.0]])
D = np.array([-0.22, 0.06, 0.0, 0.0, 0.0])
H = 380.0
VIEW = dict(x=0.0, r=90.0, z=140.0)
L0 = 175.0
TRUE_WORLD = np.array([[1050.0, 2325.0], [1200.0, 2325.0], [1350.0, 2325.0]])
COLORS = [(28, 28, 28), (81, 20, 9), (215, 185, 121), (25, 23, 192)]
IDS = [5, 3, 6, 1]
ALPHA = np.deg2rad(3.0)
ARC = np.linspace(0, 2 * np.pi, 361)
RAYS = np.stack((np.cos(ARC), np.sin(ARC)), axis=-1)


def body(points, pose):
    c, s = np.cos(pose.yaw), np.sin(pose.yaw)
    return (points - 1000 * np.array([pose.x, pose.y])) @ np.array([[c, -s], [s, c]])


def render(points, height=0.0, dz=0.0):
    """Forward renderer independent of the production inverse mapping."""
    p = np.asarray(points)
    x, y, z = -p[..., 0], p[..., 1] + 210.0, H + dz - height
    c, s = np.cos(ALPHA), np.sin(ALPHA)
    y, z = c * y - s * z, s * y + c * z
    u, v = x / z, y / z
    r2 = u * u + v * v
    gain = 1.0 - 0.22 * r2 + 0.06 * r2 * r2
    return np.stack((949.3 + 970.0 * gain * u, 527.2 + 961.0 * gain * v), axis=-1)


def draw(frame, point, h, color, radii, dz=0.0):
    """Sub-pixel locations by 4x local area integration, never rounded centres."""
    center = np.floor(render(point, h, dz)).astype(int)
    margin = int(max(radii) * 3.1) + 6
    x, y = center - margin
    size = margin * 2
    roi = frame[y : y + size, x : x + size]
    assert roi.shape[:2] == (size, size)
    pix = np.full((size * 4, size * 4, 3), frame[0, 0], np.uint8)
    paths = [
        np.rint(4 * (render(point + r * RAYS, h, dz) - (x, y)) + 1.5).astype(np.int32) for r in radii
    ]
    cv2.fillPoly(pix, paths, color)
    roi[:] = cv2.GaussianBlur(cv2.resize(pix, (size, size), interpolation=cv2.INTER_AREA), (5, 5), 0.86)


def draw_solid(frame, point, color, dz, glint=False, top_mm=60.0):
    base = render(point + 25.0 * RAYS, 0.0, dz)
    top = render(point + 15.0 * RAYS, top_mm, dz)
    poly = cv2.convexHull(np.vstack([base, top]).astype(np.float32))
    cv2.fillConvexPoly(frame, np.rint(poly * 16).astype(np.int32), color, lineType=cv2.LINE_AA, shift=4)
    if glint:
        ctr = np.rint(render(point, top_mm, dz) + [11.0, -4.0]).astype(int)
        cv2.circle(frame, ctr, 10, (247, 243, 242), -1, cv2.LINE_AA)


def jaw(x, r):
    t = math.radians(r - 180.0)
    return np.array([(L0 + x) * math.cos(t), (L0 + x) * math.sin(t)])


def camera(rng):
    # K/dist from an independent intrinsics calibration. A separate planar
    # fixture determines tilt. The 3-D position is withheld from registration.
    pts = np.mgrid[-4:5, -3:4].reshape(2, -1).T * 36.0
    board = np.column_stack((pts, np.zeros(len(pts))))
    native = render(pts - [0.0, 210.0]) + rng.normal(0.0, 0.025, pts.shape)
    lens, _ = planar_pose(board, native, Optics(K, D, size=SIZE))
    observations = []
    for dx, dy, deg in [(0.0, 0.0, 0.0), (-39.6, 0.22, 0.19), (-0.5, 0.45, 8.2), (0.65, -0.33, -8.1)]:
        p = Pose(1.2 + dx * 0.001, 2.115 + dy * 0.001, math.pi + math.radians(deg))
        observations.append(
            Fix(p, (render(body(TRUE_WORLD, p)) + rng.normal(0.0, 0.025, (3, 2))).tolist())
        )
    ext = solve_extrinsic(observations, VIEW, optics=lens)
    assert ext.pose_6d and ext.pose_6d["rms_px"] < 0.35
    return lens, ext


def scan_motion(rng, lens, *, px=False):
    def observe(deg, dz, x=0.0):
        t = np.deg2rad(deg)
        xy = body(TRUE_WORLD, Pose(1.2, 2.115, np.pi))
        pts = xy @ np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        obs = render(pts + (0.0, x), 0.0, dz) + rng.normal(0.0, 0.012, (3, 2))
        return dict(x=x, r=90.0 + deg, z=VIEW["z"] + dz, centres=obs.tolist())

    return fit_ring_motion_scan(
        observe(0, 0),
        observe(0, -45),
        observe(-10, 0),
        observe(10, 0),
        px=observe(0, 0, 12.0) if px else None,
        optics=lens,
    )


def calibration(rng, lens, true_h, *, px=False):
    scan = scan_motion(rng, lens, px=px)
    # Physical release near an outer ring, with five-exposure median noise.
    drop = jaw(66.0, 124.0) + rng.normal(0.0, 0.075, 2)

    def centroid(dz):
        points = render(drop, true_h, dz) + rng.normal(0.0, 0.05, (5, 2))
        return np.median(points, axis=0).tolist()

    high, low = centroid(0.0), centroid(-45.0)
    proof = measure_parallax(scan, high, low, VIEW["z"], VIEW["z"] - 45.0)
    h = proof["h_eff_mm"]
    model = solve_from_scan_and_drop(
        scan, high, 66.0, 124.0, 65.0, observation="centroid", effective_height_mm=h
    )
    scan.update(h_eff_mm=h, parallax=proof)
    return scan, model


def holdout(index, rng, output=None, *, capture=None, shift=None, course=None):
    lens, ext = camera(rng)
    t = [-0.15, 0.15][index % 2] if index % 5 == 0 else float(rng.uniform(-0.15, 0.15))
    true_h = 20.0 + 22.0 * index / 199.0
    if capture is None:
        scan, model = calibration(rng, lens, true_h)
        top_mm = 60.0
    else:
        scan, model, top_mm = capture(rng, lens, true_h, index, t)
    dx, dy = rng.uniform(-25.0, 25.0, 2)
    yaw = rng.uniform(-4.0, 4.0)
    if index < 8:
        dx, dy, yaw = (
            (25.0 if index & 1 else -25.0),
            (25.0 if index & 2 else -25.0),
            (4.0 if index & 4 else -4.0),
        )
    if course is not None:
        # Use a separate on-course series. Keep all the wide-range bench
        # cases, including ones which would overlap the actual station.
        dx, dy, yaw = 0.05 * dx, 0.05 * dy, 0.02 * yaw
        shift = course
        center_y = course.nominal.y
    else:
        center_y = 2.115
    true = Pose(1.2 + 0.001 * dx, center_y + 0.001 * dy, math.pi + math.radians(yaw))
    targets = body(TRUE_WORLD, true)
    poses = NS(
        camera_ops_mode="direct",
        camera_ops_extrinsic=ext.document(),
        place_view=NS(**VIEW),
        hand_eye_scan=scan,
        hand_eye=asdict(model),
        work_z=dict(ground_layer1_z=6.0, ground_layer2_z=6.0 + top_mm),
        limits=dict(
            x=dict(min_limit=0.0, max_limit=77.4),
            r=dict(min_limit=-110.0, max_limit=220.0),
            z=dict(min_limit=0.0, max_limit=144.7, safe=90.0),
        ),
    )
    field, nominal = arena() if course is None else (course.field, course.nominal)
    max_x = 0.0
    max_shift = 0.0
    shifts = 0
    cfg = RingCfg(direct=True, body_reference_uv=(1.0, 0.0))
    errors, placed, absolute = [None] * 6, [None] * 3, [None] * 3
    ground_truth = targets.copy()
    # Exercise a separately taught stack observation height, across a
    # continuous range. Preserve the original random holdouts and residuals.
    delta = -22.0 + 26.5 * ((index * 89) % 200) / 199.0
    poses.place_view.stack_z = VIEW["z"] + delta
    for layer in (1, 2):
        stacked = layer == 2
        if stacked:
            # The top support is where the first part landed, including its
            # release error. Do not put the first layer back on ideal rings.
            targets = np.asarray(placed)
        white = np.array([206.0, 206.0, 206.0]) * (1 + t * np.array([1.0, 0.0, -1.0]))
        frame = np.empty((SIZE[1], SIZE[0], 3), np.uint8)
        frame[:] = white
        for i, point in enumerate(targets):
            if not stacked:
                radii = [r + offset for r in (47.5, 39.0, 31.0, 23.0, 15.0) for offset in (0.82, -0.82)]
                draw(frame, point, 0.0, (43, 42, 40), radii)
            else:
                bgr = np.clip(
                    np.array(COLORS[(index + i) % 4]) * (1 + t * np.array([1.0, 0.0, -1.0])), 0.0, 255.0
                )
                draw_solid(
                    frame,
                    point,
                    tuple(map(float, bgr)),
                    delta,
                    glint=bool((index + i) % 3),
                    top_mm=top_mm,
                )
        if not stacked:
            detector = RingStationDetector(cfg, optics=lens)
            hit = detector.detect(frame)
            assert hit.detected and detector.refined_count == 3, (
                index,
                hit.detail,
                detector.refined_count,
            )
            observed = [(r.center_x, r.center_y) for r in hit.rings]
            pixel = np.linalg.norm(render(targets) - observed, axis=1)
            opt_ms = hit.process_ms
        else:
            info = {}
            feature = FeaturePlane.from_scan(scan, top=top_mm, view_delta=delta)
            profile = direct_axes(cfg, ext.document(), feature)
            result = top_triplet(frame, profile, diagnostics=info, optics=lens)
            assert result and info["pass_index"] == 0, (index, info)
            observed = result["centers"]
            samples = measure_materials(frame, top_only=True, plane=feature, optics=lens)
            hits = sorted(samples, key=lambda a: a.center_x)
            assert len(hits) == 3, (index, hits)
            for i, hit in enumerate(hits):
                assert hit.color_id == IDS[(index + i) % 4], (index, i, hit)
                assert math.dist((hit.center_x, hit.center_y), observed[i]) < 2.0, (index, hit, observed)
        loc = register(
            ext,
            "STORAGE_2" if stacked else "STORAGE_1",
            observed,
            stacked=stacked,
            scan=scan,
            image_order=True,
            view_delta=delta if stacked else 0.0,
        )
        assert 1000 * math.dist(loc.true_pose[:2], true[:2]) < 3.0, (index, loc, true)
        if output is not None:
            output(index, layer, frame, observed)
        stage = "STORAGE_2" if stacked else "STORAGE_1"
        # Store paired noise draws by physical ring. A different QR ring
        # permutation must not select a different noise sequence.
        if course is not None:
            course.begin(index, stage, true, loc.true_pose)
        paper = stack_paper(frame, profile, ext, scan, delta) if stacked else None
        pixels = loc.placement_pixels(ext, stage, paper)
        if stacked:
            correction = max(math.dist(ext.body(p), ext.body(q)) for p, q in zip(pixels, loc.ground))
            assert correction <= (0.75001 if paper is not None else 0.25001)
            if paper is not None:
                # A camera can be bumped. A disagreeing second reference must
                # have no effect, even if the three circles fit one another.
                assert loc.placement_pixels(ext, stage, tuple(reversed(paper))) == loc.placement_pixels(
                    ext, stage
                )
        else:
            assert pixels is loc.ground
        prepared = []
        for i in range(3):
            # The actual mission solver sees only the registered pose and the
            # three measured pixels. All lookup and stroke limits are live.
            goal = RingTarget(poses, i + 1, stacked, pixels, ground_plane=True)
            aligned = loc.true_pose
            planned = goal.plan(stage, field, nominal, aligned, aligned)
            # Freeze the parent random stream. A refined placement can change
            # whether a shift is needed. That must never select easier or
            # harder calibration, camera and release draws for later cases.
            sampling = planned
            if stacked and pixels != loc.ground:
                raw_target = RingTarget(poses, i + 1, True, loc.ground, ground_plane=True)
                sampling = raw_target.plan(stage, field, nominal, aligned, aligned)
            if sampling["step_mm"]:
                slip, noise = float(rng.normal(0.0, 0.18)), float(rng.normal(0.0, 0.09))
            else:
                aux = np.random.default_rng(237800 + index * 6 + (layer - 1) * 3 + i)
                slip, noise = float(aux.normal(0.0, 0.18)), float(aux.normal(0.0, 0.09))
            prepared.append(
                (
                    goal,
                    planned,
                    slip,
                    noise,
                    rng.normal(0.0, 0.17),
                    rng.uniform(-0.15, 0.15),
                    rng.normal(0.0, 0.19, 2),
                )
            )
        order = (
            tuple(permutations(range(3)))[(index // (6 if stacked else 1)) % 6] if shift else range(3)
        )
        for turn, i in enumerate(order):
            goal, solution, slip, noise, stroke, angle, release = prepared[i]
            move = solution["step_mm"]
            if shift is not None:
                move, solution, assisted = shift(
                    index, stage, goal, field, nominal, aligned, turn, slip, noise
                )
                shifts += int(assisted)
            elif move:
                shifts += 1
                move += slip
                observed_pose = body_target(aligned, forward_mm=move + noise)
                solution = goal.plan(stage, field, nominal, aligned, observed_pose, measured_only=True)
            x, r = solution["x"], solution["r"]
            assert 0 <= x <= 77.4 and -110.0 <= r <= 220.0 and abs(move) <= 200.0, (index, i, x, r, move)
            max_x = max(x, max_x)
            max_shift = max(abs(move), max_shift)
            # ±0.15° quiet band, 0.01 units on wire, residual X, release scatter.
            landed = jaw(round(x, 2) + stroke, round(r, 2) + angle)
            if course is None:
                landed += np.array([move, 0.0]) + release
            else:
                landed = course.contact(landed) + release
            if not stacked:
                placed[i] = landed
            else:
                absolute[i] = float(np.linalg.norm(landed - ground_truth[i]))
            errors[(layer - 1) * 3 + i] = float(np.linalg.norm(landed - targets[i]))
        if course is not None:
            course.restore_station()
    return dict(
        case=index,
        stack_dz=delta,
        correction_mm=correction,
        paper=paper is not None,
        abs1=absolute[0],
        abs2=absolute[1],
        abs3=absolute[2],
        truth_mm=true_h,
        estimated_mm=scan["h_eff_mm"],
        white=t,
        dx=dx,
        dy=dy,
        yaw=yaw,
        max_x_mm=max_x,
        max_shift_mm=max_shift,
        shifts=shifts,
        ring_px=float(max(pixel)),
        ring_ms=opt_ms,
        **dict(zip(["ring1", "ring2", "ring3", "stack1", "stack2", "stack3"], errors)),
    )
