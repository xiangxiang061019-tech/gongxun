"""C2 SE(2) paths on a visibility graph. Geometry in mm and radians."""

from __future__ import annotations

import ctypes as C
from dataclasses import dataclass, replace
import math
from math import atan2, cos, hypot, pi, sin
from struct import pack, unpack

from .field_layout import template

PURE_TURN, ZONE_DEPART, ZONE_RETURN, CBF_EN, ROLLING_EXIT = 1, 2, 4, 8, 16
STAGES = (
    "QR_SCAN",
    "RAW_PICK_1",
    "ROUGH_1",
    "STORAGE_1",
    "RAW_PICK_2",
    "ROUGH_2",
    "STORAGE_2",
    "RETURN_TO_START",
)
D = C.c_double
RADIUS = 0.2246
FLY = "QR_FLYBY"


def stops(layout, zone):
    if zone not in (1, 2):
        raise ValueError("需要启停区 01 或 02")
    l, b, r, t = template()["start_zones"][zone - 1]["rect"]
    park = ((l + r) / 2, (b + t) / 2, pi / 2)
    k = layout["docks"]
    qr = (layout["qr"]["center_x_mm"], k["bottom_y_mm"], 0.0)
    raw = (k["raw_x_mm"], layout["turntable"]["center_y_mm"], pi / 2)
    rough = (k["rough_x_mm"], 1200.0, -pi / 2)
    store = (1200.0, k["storage_y_mm"], pi)
    # Reserve 4 mm for return tracking error. Never relocate the launch pose.
    return [park, qr, raw, rough, store, raw, rough, store, (park[0], park[1] + 4, park[2])]


def wrap(x):
    return atan2(sin(x), cos(x))


def vec(a, b):
    return b[0] - a[0], b[1] - a[1]


def mix(a, b, u):
    return tuple(x + u * (y - x) for x, y in zip(a, b))


def f32(x):
    return unpack("<f", pack("<f", x))[0]


@dataclass(frozen=True)
class Curve:
    a: tuple
    b: tuple
    ta: tuple
    tb: tuple
    h: float
    yaw: float = 0.0
    sweep: float = 0.0
    flags: int = CBF_EN
    ta_yaw: float = 0.0
    tb_yaw: float = 0.0
    ceiling: float = 1.0
    scan: bool = False
    departure: tuple = ()  # (extra lateral reserve mm, ceiling m/s, end y mm)
    aperture: bool = False  # local slow passage, never a wire flag

    def vector(self):
        return (
            *self.a,
            *self.b,
            *self.ta,
            *self.tb,
            self.yaw,
            self.sweep,
            self.ta_yaw,
            self.tb_yaw,
        )

    def at(self, u):
        w = u * u * (3 - 2 * u)
        v = u * (1 - u)
        return tuple(
            a + d * w + v * ((1 - u) * l - u * r)
            for a, d, l, r in zip(
                (*self.a, self.yaw),
                (*vec(self.a, self.b), self.sweep),
                (*self.ta, self.ta_yaw),
                (*self.tb, self.tb_yaw),
            )
        )

    def controls(self):
        """Bézier controls of the unwrapped Hermite pose, in path order."""
        a, b = (*self.a, self.yaw), (*self.b, self.yaw + self.sweep)
        l, r = (*self.ta, self.ta_yaw), (*self.tb, self.tb_yaw)
        return a, tuple(x + d / 3 for x, d in zip(a, l)), tuple(x - d / 3 for x, d in zip(b, r)), b

    def derivatives(self, u):
        v = 6 * u * (1 - u)
        q = tuple(
            zip(
                (*vec(self.a, self.b), self.sweep), (*self.ta, self.ta_yaw), (*self.tb, self.tb_yaw)
            )
        )
        return (
            tuple(d * v + l * (1 - 4 * u + 3 * u * u) + r * u * (3 * u - 2) for d, l, r in q),
            tuple(d * (6 - 12 * u) + l * (6 * u - 4) + r * (6 * u - 2) for d, l, r in q),
        )

    def span(self, lo, hi):
        if not 0 <= lo < hi <= 1:
            raise ValueError("无效的曲线区间")
        f = hi - lo
        a, b = self.at(lo), self.at(hi)
        t, u = ([v * f for v in self.derivatives(k)[0]] for k in (lo, hi))
        return Curve(
            a[:2],
            b[:2],
            tuple(t[:2]),
            tuple(u[:2]),
            self.h * f,
            a[2],
            b[2] - a[2],
            self.flags,
            t[2],
            u[2],
            self.ceiling,
            self.scan,
            aperture=self.aperture,
        )

    def wire(self):
        def mm(v):
            return tuple(f32(x * 0.001) * 1000 for x in v)

        return Curve(
            mm(self.a),
            mm(self.b),
            mm(self.ta),
            mm(self.tb),
            self.h,
            f32(self.yaw),
            f32(self.sweep),
            self.flags,
            f32(self.ta_yaw),
            f32(self.tb_yaw),
            self.ceiling,
            self.scan,
            aperture=self.aperture,
        )


def straight(a, b):
    d = vec(a, b)
    return Curve(a, b, d, d, hypot(*d))


def in_channel(x, y):
    return (1000 <= y <= 1400 and (550 <= x <= 1000 or 1400 <= x <= 1850)) or (
        1000 <= x <= 1400 and (550 <= y <= 1000 or 1400 <= y <= 1850)
    )


def certify(field, c, min_gap=None):
    """Prove the swept OBB clearance, including the binary32 representation."""
    if min_gap is None:
        min_gap = 5.0 if c.flags & (ZONE_DEPART | ZONE_RETURN) else 8.0
    bound = math.inf
    proof = (D * 2)()
    for part in (c, c.wire()):
        if not field.native.r1_certify(*field.args, (D * 12)(*part.vector()), min_gap, proof):
            raise ValueError(f"连续扫掠净空不足 {min_gap:g} mm，{c.a} → {c.b}")
        bound = min(bound, proof[0])
    return bound


def _centres(f, a, b):
    """Medial axes, dock projections, support corners and circle tangencies."""
    d = f.layout["docks"]
    xs = {250.0, 320.0, 1200.0, 2080.0, 2150.0, d["rough_x_mm"], d["raw_x_mm"]}
    ys = {250.0, 320.0, 1200.0, 2080.0, 2150.0, d["storage_y_mm"], d["bottom_y_mm"]}
    xs.add(
        (1850 + f.layout["turntable"]["center_x_mm"] - f.layout["turntable"]["diameter_mm"] / 2) / 2
    )
    nodes = {(x, y) for x in xs for y in ys}
    nodes.update(((a[0], b[1]), (b[0], a[1]), (a[0], 1200.0), (b[0], 1200.0)))
    for _, (x0, y0, x1, y1), radius in f.solids[8:]:
        for pad in (161.0, 217.0):
            for x in (x0 - pad, x1 + pad):
                nodes.update((x, y) for y in (y0 - pad, y1 + pad, a[1], b[1], 1200.0))
            for y in (y0 - pad, y1 + pad):
                nodes.update((x, y) for x in (a[0], b[0], 1200.0))
        if radius:
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            for j in range(16):
                t = j * pi / 8
                nodes.add((cx + (radius + 215) * cos(t), cy + (radius + 215) * sin(t)))
    return sorted(p for p in nodes if 147 < p[0] < 2253 and 147 < p[1] < 2253)


def _visible(f, a, b, gap):
    # The berth guide uses the larger of two axis-aligned footprints.
    # Its vertical protection span keeps the launch yaw exactly fixed.
    if min(*a, *b, 2400 - max(*a, *b)) <= 150.01:
        gap = min(4.95, gap)
    ray = f.native.r1_visible
    return (
        math.dist(a, b) > 1
        and ray(*f.args, *a, *b, 0.0, gap) > 0
        and ray(*f.args, *a, *b, pi / 2, gap) > 0
    )


def visibility(field, a, b, margin=9.0, outer=False, *, layer=-1, additional=()):
    """Dual-axis visibility plus optional orientation-specific guides."""
    if _visible(field, a, b, margin) and not outer:
        return [a, b]
    points = sorted(set(_centres(field, a, b)).union(additional).difference((a, b)))
    nodes = [a, b, *points]
    n = len(nodes)
    edges = (C.c_int * n)()
    xy = (D * (2 * n))(*(v for p in nodes for v in p))
    size = field.native.r1_graph(*field.args, n, xy, margin, int(outer), layer, edges)
    if size <= 0:
        raise ValueError("场地没有连通的安全通道")
    return [nodes[i] for i in edges[:size][::-1]]


def oriented_guides(field, start, end, stage):
    """Use support corners of inflated fixed islands and movable fixtures.

    A vertical guide point at a wall is displaced in the optimization by
    the protected launch lattice. Try both orientations through a slit and
    a larger pad first to prefer a route that can also turn on approach.
    """
    a = (start[0], 285.0) if stage == STAGES[0] else start[:2]
    b = (end[0], 285.0) if stage == STAGES[-1] else end[:2]
    choices = []
    for layer, pad, r in ((-1, 178.0, 11.0), (0, 158.0, 10.0), (1, 158.0, 10.0)):
        extra = {
            (x, y)
            for _, (x0, y0, x1, y1), radius in field.solids
            for x in (x0 - pad, x1 + pad)
            for y in (y0 - pad, y1 + pad)
            if 147 < x < 2253 and 147 < y < 2253
        }
        try:
            path = visibility(field, a, b, r, layer=layer, additional=extra)
            if path not in choices:
                choices.append(path)
        except ValueError:
            continue
    yield from sorted(choices, key=lambda p: sum(map(math.dist, p, p[1:])))


# Weights in wheel coordinates for k², h_s², k⁴, h², (k-h)²,
# seed regularisation and k⁶. The turn-overlap weight is separate.
BASE_WEIGHTS = (0.006, 0.00014, 0.0, 0.0, 0.0, 1.0, 0.0)
BEND_WEIGHTS = (0.012, 0.00009, 0.019, 0.07, 0.07, 0.60, 0.00035)
CONFINED_WEIGHTS = (0.010, 0.00008, 0.020, 0.08, 0.008, 0.0, 0.0009)
# Turn and yaw penalties for long detours, reduced near pinch points so
# that obstacle distance has priority over the wheel-effort estimate.
WIDE = (0.008, 0.0003, 0.0, 0.01, 0.012, 0.2, 0.0)
SLIT = (0.001, 0.000025, 0.0, 0.0, 0.0, 0.1, 0.0)
CROSS = (0.004, 0.00001, 0.0, 0.002, 0.0003, 0.35, 0.0)
ANCHOR = (0.002, 0.00004, 0.0, 0.0, 0.004, 1.0, 0.0)
BYPASS = (0.0008, 0.000005, 0.000003, 0.0, 0.0004, 0.25, 0.0)


def optimize(
    f,
    control,
    mask,
    *,
    iterations=26,
    gap=20.0,
    couple=0.010,
    weights=BASE_WEIGHTS,
    obstacle_weight=1.0,
    bend=(0.0, 1.0, 0.60),
):
    n = len(control)
    if not 3 <= n <= 25:
        raise ValueError("轨迹结点数不在下位机范围")
    v = (D * (3 * n))(*(v for x, y, t in control for v in (0.001 * x, 0.001 * y, RADIUS * t)))
    free = (D * (3 * n))(*(a for m in mask for a in m))
    out = (D * (3 * n + 10))()
    if len(weights) != 7 or len(bend) != 3 or len(mask) != n or any(len(m) != 3 for m in mask):
        raise ValueError("轨迹优化维数无效")
    if not f.native.r1_optimize(
        *f.args,
        n,
        v,
        free,
        iterations,
        gap,
        couple,
        (D * 11)(*weights, obstacle_weight, *bend),
        out,
    ):
        raise ValueError("轨迹优化失败")
    stats = tuple(out[:10])
    if not math.isfinite(stats[1]) or stats[1] > stats[0] + 1e-8:
        raise ValueError("优化代价未收敛")
    return [(v[i] * 1000, v[i + 1] * 1000, v[i + 2] / RADIUS) for i in range(0, n * 3, 3)], stats


def cardinal(points, depart=False, home=False):
    """Position + first jet of a cardinal cubic, including linear end ghosts."""
    knots = []
    for i, b in enumerate(points):
        if i == 0:
            q = b
            t = tuple(y - x for x, y in zip(b, points[1]))
        elif i == len(points) - 1:
            q = b
            t = tuple(y - x for x, y in zip(points[i - 1], b))
        else:
            a, d = points[i - 1], points[i + 1]
            q = tuple((x + 4 * y + z) / 6 if x != y or y != z else y for x, y, z in zip(a, b, d))
            t = tuple((z - x) * 0.5 for x, z in zip(a, d))
        knots.append((q, t))
    curves = []
    for k, ((a, l), (b, r)) in enumerate(zip(knots, knots[1:])):
        flag = CBF_EN
        if depart and k == 0:
            flag |= ZONE_DEPART
        if home and k == len(knots) - 2:
            flag |= ZONE_RETURN
        curves.append(
            Curve(
                a[:2],
                b[:2],
                l[:2],
                r[:2],
                math.dist(a[:2], b[:2]),
                a[2],
                b[2] - a[2],
                flag,
                l[2],
                r[2],
            )
        )
    return curves


def _subdivide(path, step):
    pts = [path[0]]
    for a, b in zip(path, path[1:]):
        n = max(1, round(math.dist(a, b) / step))
        pts.extend(mix(a, b, i / n) for i in range(1, n + 1))
    return pts


def _seeds(f, start, end, stage, path, spacing=254.0):
    depart, home = stage in (STAGES[0], FLY), stage == STAGES[-1]
    core = _subdivide(path, spacing)
    if depart:
        # The wire yaw pi/2 rounds up, increasing the Y support by 6 nm.
        # Round the reference Y inward by one binary32 ULP. The field
        # transform and the independent plant still start at the true centre.
        core = [(start[0], start[1] + 0.000020), mix(start[:2], path[0], 0.47), *core]
    if home:
        core += [mix(end[:2], path[-1], 0.47), end[:2]]
    n = len(core)
    if n < 3:
        core.insert(1, mix(*core, 0.5))
        n += 1
    motion = wrap(end[2] - start[2])
    if abs(abs(motion) - pi) < 0.01:
        motion = -pi
    # Prefer the same forward/backward sense across a bend. Distribute turns
    # by blending tangent headings before minimising their curvature overlap.
    t0 = atan2(*vec(*core[:2])[::-1])
    direction = pi if cos(t0 - start[2]) < 0 else 0.0
    pts = []
    mask = []
    for k, (x, y) in enumerate(core):
        theta = start[2] + motion * k / (n - 1)
        if not k or k == n - 1:
            m = (0, 0, 0)
        elif (depart and k < 3) or (home and k >= n - 3):
            theta = start[2] if depart else start[2] + motion
            m = (0, 0, 0)
        else:
            heading = atan2(*vec(core[k - 1], core[k + 1])[::-1]) + direction
            if not depart and not home and abs(wrap(heading - theta)) < 1.6:
                theta += 0.74 * wrap(heading - theta)
            elif depart:
                theta = start[2] + motion * min(1.0, (k - 2) / 2)
            elif home:
                theta = start[2] + motion * min(1.0, k / max(2, n // 2))
            m = (1, 1, 1)
        pts.append((x, y, theta))
        mask.append(m)
    return pts, mask


def topologies(f, start, end, stage):
    a, b = start[:2], end[:2]
    depart = stage in (STAGES[0], FLY)
    home = stage == STAGES[-1]

    def lead(x):
        # A nearby referee obstacle can mask the usual end of the vertical
        # lead. Search progressively shorter guides before declaring no path.
        for y in (319.0, 300.0, 265.0, 225.0, 190.0):
            if min(f.sample(x, y, t).distance for t in (0.0, pi / 2)) >= 5.0 - 1.0e-6:
                return x, y
        return x, 190.0

    p = lead(a[0]) if depart else a
    q = lead(b[0]) if home else b
    routes = set()

    def unique(path):
        key = tuple(path)
        if key in routes:
            return False
        routes.add(key)
        return True

    if home:
        # Seed the clear outside lane. The final throat is still vertical.
        # This is a sequence of visibility-checked support points. The
        # optimizer can move every point before the protected approach.
        docks = f.layout["docks"]
        if b[0] < 1200:
            x = docks["rough_x_mm"]
            entry = template()["stations"]["rough"]["rect"][1] - 160.0
            path = [p, (x, p[1]), (x, float(entry)), q]
        else:
            x = docks["raw_x_mm"]
            tt = f.layout["turntable"]
            flank = (1850.0 + tt["center_x_mm"] - tt["diameter_mm"] / 2) / 2.0
            path = [p, (x, min(p[1], 2080.0)), (flank, tt["center_y_mm"]), q]
        if all(_visible(f, u, v, 8.0) for u, v in zip(path, path[1:])) and unique(path):
            yield path
    if _visible(f, p, q, 9.0):
        unique([p, q])
        yield [p, q]
    if abs(b[0] - a[0]) > 120 and abs(b[1] - a[1]) > 120:
        corners = sorted(
            ((p[0], q[1]), (q[0], p[1])), key=lambda r: -max(abs(r[0] - 1200), abs(r[1] - 1200))
        )
        for mid in corners:
            if _visible(f, p, mid, 9.0) and _visible(f, mid, q, 9.0):
                path = [p, mid, q]
                if unique(path):
                    yield path
    deferred = []
    for margin, outer in ((10.0, False), (9.0, True), (8.0, False)):
        try:
            path = visibility(f, p, q, margin, outer)
        except ValueError:
            continue
        if unique(path):
            # Two closely spaced supports on a departure can force a
            # useless reversal. Try a straighter oriented slit first.
            if (home and len(path) > 6) or (
                (depart or home) and len(path) > 3 and min(map(math.dist, path, path[1:])) < 120.0
            ):
                deferred.append(path)
            else:
                yield path
    if f.layout["obstacles"]:
        for path in oriented_guides(f, start, end, stage):
            if unique(path):
                yield path
    yield from deferred


def berth(
    f,
    start,
    end,
    path,
    pitch=78.125,
    advance=93.75,
    drop=0.0,
    bias=0.0,
    gap=30.0,
    spacing=250.0,
    extra=(),
    shift=0.0,
):
    """Lattice near a wall where a bend needs short CBF tube intervals.

    The first three collinear controls give an exactly vertical span. Uniform
    dyadic pitch keeps the equal-parameter derivatives reproducible on M4F
    even after subdividing the adjacent curve. All later controls are free.
    """
    direction = 1.0 if start[0] < 1200 else -1.0
    x = f32(start[0] * 0.001) * 1000
    y = f32((start[1] + 0.000020) * 0.001) * 1000
    launch = [(x, y + j * pitch - (shift if j == 1 else 0.0), start[2]) for j in range(3)]
    p = (x + direction * advance, y + 3 * pitch - drop, start[2] + bias)
    q = (p[0], min(340.0, p[1]))
    core = _subdivide([q, *path[1:]], spacing)[1:]
    knots = [*launch, p, *[(*pt, end[2]) for pt in core], *extra]
    if len(knots) > 25:
        raise ValueError("启停区路线过长")
    mask = [
        (0, 0, 0) if j < 4 or j >= len(knots) - 1 - len(extra) else (1, 1, 1)
        for j in range(len(knots))
    ]
    sol, stats = optimize(f, knots, mask, iterations=25 if extra else 24, gap=gap)
    for k in range(4, len(sol) - 1 - len(extra)):
        quantum = 6 * 1000 * 2 ** (-22 + 3 * (3 if k == 4 else 2))
        a, b, t = sol[k]
        sol[k] = (x + round((a - x) / quantum) * quantum, y + round((b - y) / quantum) * quantum, t)
    return cardinal(sol, True), stats


def fly_curves(field, zone, *, alternate=False):
    """Fit the two free ends of a horizontal 300 mm camera exposure lane.

    The right berth arrives westbound. A half-turn in *translation* is
    needed after crossing the board. The wrist/camera yaw remains constant
    until clear. The left berth goes straight through. Both the turn and the
    scan lane are genuine rolling spans in the single 24-SEG transaction.
    """
    start, qr, raw = stops(field.layout, zone)[:3]
    direction = 1.0 if start[0] < qr[0] else -1.0
    reverse = direction < 0
    # Allocate the limited SEG budget between the end-wall cells and
    # the exit. These are knot scale and search weights. The two free
    # portions are solved afresh on the actual obstacle model.
    guard = ()
    initial_gap = 34.0
    pressure = 1.0
    weights = BASE_WEIGHTS
    iterations = 68 if reverse else 45
    if reverse and not alternate:
        pitch, advance, shift, bias, spacing, tail = 54.6875, 46.875, 31.25, 0.0, 380.0, 235.0
        approach, offset, lead, step, bend = 210.0, 40.0, 165.0, 660.0, 205.0
        initial_gap, gap, coupling = 24.0, 17.0, 0.03
        guard = (2.8, 0.18, 267.0)
        pressure, weights, iterations = 8.0, CONFINED_WEIGHTS, 57
    elif reverse:
        pitch, advance, shift, bias, spacing, tail = 46.875, 140.625, 23.4375, 0.0, 330.0, 280.0
        approach, offset, lead, step, bend = 250.0, 45.0, 300.0, 385.0, 264.0
        gap, coupling = 26.0, 0.05
    elif not alternate:
        pitch, advance, shift, bias, spacing, tail = (
            46.875,
            35.15625,
            23.4375,
            -0.046875,
            380.0,
            110.0,
        )
        approach, offset, lead, step, bend = 250.0, 30.0, 460.0, 345.0, 205.0
        initial_gap, gap, coupling = 24.0, 21.0, 0.001
        guard = (3.0, 0.205, 235.0)
        weights = (0.045, 0.0006, 0.003, 0.01, 0.1, 0.45, 0.00025)
        pressure, iterations = 2.0, 45
    else:
        pitch, advance, shift, bias, spacing, tail = 62.5, 93.75, 15.625, -0.375, 160.0, 110.0
        approach, offset, lead, step, bend = 225.0, 40.0, 210.0, 240.0, 235.0
        gap, coupling = 29.0, 0.10
    y = qr[1] - offset
    xc = qr[0] - direction * approach
    guide = [start[:2], (xc - direction * tail, y)]
    entry, initial = berth(
        field,
        start,
        qr,
        guide,
        pitch,
        advance,
        -46.875,
        bias,
        initial_gap,
        spacing,
        ((xc, y, 0.0), (xc + direction * tail, y, 0.0)),
        shift,
    )
    run = entry[:-1]
    run[0] = replace(run[0], departure=guard)
    x = xc + 300 * direction
    if not reverse:
        # Allow wheel feedback to settle before the exposure interval.
        run[-1] = replace(run[-1], ceiling=0.290)
    # Leave room for the closed-loop speed ripple during the 300 mm exposure.
    run.append(replace(straight((xc, y), (x, y)), ceiling=0.284, scan=True))
    if reverse:
        # Keep the deceleration OUT of the exposure window. The change of
        # direction has no cusp. A positive velocity is required at every join.
        run.append(straight((x, y), (x - 49.0, y)))
        x -= 49.0
        radius = 1000.0 / 128
        turn = [(x + k * radius, y, 0.0) for k in (2, 1, 0, -1)]
        y -= 2 * radius
        turn.extend((x + k * radius, y, 0.0) for k in (-1, 0, 1, 2))
        run.extend(cardinal(turn)[2:-2])
    net = [(x + k * lead, y, 0.0) for k in (-1, 0, 1)]
    arc = _subdivide([net[-1][:2], (raw[0], bend), raw[:2]], step)
    net.extend((*p, raw[2] if p[1] > bend else 0.0) for p in arc[1:])
    free = [(0, 0, 0) if k < 3 or k == len(net) - 1 else (1, 1, 1) for k in range(len(net))]
    sol, stats = optimize(
        field,
        net,
        free,
        iterations=iterations,
        gap=gap,
        couple=coupling,
        weights=weights,
        obstacle_weight=pressure,
    )
    run.extend(cardinal(sol)[1:])
    return run, tuple(a + b for a, b in zip(initial, stats))


def throat(f, start, end, variant=0, guide=None):
    """Align the rolling chain with the mouth of an unobstructed aisle.

    The free angular controls on each apron join a straight by two ghost
    points with zero yaw. A single physical straight replaces all zero-yaw
    intervals. In particular there is no hidden brake in the 400 mm aisle.
    """
    a, b = start[:2], end[:2]
    if (
        abs(a[1] - b[1]) > 1.0e-6
        or a[0] <= b[0]
        or (not guide and not _visible(f, a, b, 8.0))
        or abs(start[2] - pi / 2) > 0.01
        or abs(end[2] + pi / 2) > 0.01
    ):
        return
    cuts = template()["no_drive"]
    room = min(a[0] - max(k[2] for k in cuts), min(k[0] for k in cuts) - b[0])
    # Use a finer dyadic spacing on the open straight. Initially spread
    # the yaw nearly linearly, with a short taper towards the channel. The
    # gradient solve then moves both angular nets independently according
    # to the true obstacles. Keep lateral-shift options for a partial block.
    dx, n, gap = ((36, 2, 28.0), (24, 4, 28.0), (32, 3, 26.0), (23, 4, 17.0))[variant]
    dx = (
        (
            max(16, round(dx * min(1.0, room / 230.0)))
            if variant == 3
            else 4 * max(4, round(dx * 0.25 * min(1.05, room / 230.0)))
        )
        * 1000
        / 512
    )
    pts, mask = [], []
    for t, (x, y, angle) in enumerate((start, end)):
        x = f32(x * 0.001) * 1000
        d = 1 if t else -1
        for k in range(n + 4) if not t else range(n + 3, -1, -1):
            taper = (
                max(0.0, 1 - k / (n + 0.5)) ** 1.1 if variant == 3 else max(0.0, 1 - k / (n + 0.3))
            )
            pts.append((x + d * dx * k, y, angle * taper))
            mask.append((0, 0, int(0 < k <= n)))
    if variant == 3:
        sol, stats = optimize(
            f,
            pts,
            mask,
            iterations=35,
            gap=gap,
            weights=(0.010, 1.0e-5, 0.0, 0.010, 0.0, 64.0, 0.0),
        )
    else:
        sol, stats = optimize(f, pts, mask, iterations=25, gap=gap)
    r = cardinal(sol)
    m = n + 2
    if r[m].a[0] - r[-m].a[0] > 50:
        if not guide:
            return r[:m] + [straight(r[m].a, r[-m].a)] + r[-m:], stats
        # A partial obstruction can be passed by a smooth lateral shift
        # while the heading remains aligned. Three collinear controls on
        # each side keep both arc curvatures zero at the apron joins.
        x, y = r[m].a
        spans = 5 if variant == 1 else 8
        step = (r[-m].a[0] - x) / spans
        points = []
        freedom = []
        for j in range(-1, spans + 2):
            u, v = x + step * j, y
            free = 2 <= j <= spans - 2
            if free:
                for p, q in zip(guide, guide[1:]):
                    if p[0] >= u >= q[0] and p[0] > q[0]:
                        v = mix(p, q, (u - p[0]) / (q[0] - p[0]))[1]
                        break
            points.append((u, v, 0.0))
            freedom.append((0, int(free), 0))
        net, extra = optimize(
            f, points, freedom, iterations=40, gap=24.0, couple=0.005, obstacle_weight=12.0
        )
        return r[:m] + cardinal(net)[1:-1] + r[-m:], tuple(s + t for s, t in zip(stats, extra))


def crossing(f, start, end, center, pitch=105.0):
    """Right-angle transit through a narrow intersection.

    Keep both guide arms on the corridor axes and free the inside knot. The
    three zero-yaw-rate controls on each axis are also the C2 join boundary.
    """
    pts, mask = [], []
    turn = wrap(end[2] - start[2])
    for i, p in enumerate((start, end)):
        L = math.dist(p[:2], center)
        if L < 4 * pitch:
            return
        ray = tuple((u - v) / L for u, v in zip(p, center))
        for j in range(4, 0, -1) if i == 0 else range(1, 5):
            d = pitch * j if j < 4 else L
            pts.append((center[0] + d * ray[0], center[1] + d * ray[1], start[2] + turn * i))
            mask.append((0, 0, 0))
        if not i:
            pts.append((*center, start[2] + turn * 0.5))
            mask.append((1, 1, 1))
    sol, stats = optimize(f, pts, mask, gap=25.0, couple=0.015)
    return cardinal(sol), stats


def reverse_home(curves):
    """Reverse a rolling launch from a protected berth into its exact return."""
    result = []
    for c in reversed(curves):
        flags = CBF_EN | (ZONE_RETURN if c.flags & ZONE_DEPART else 0)
        result.append(
            Curve(
                c.b,
                c.a,
                tuple(-v for v in c.tb),
                tuple(-v for v in c.ta),
                c.h,
                c.yaw + c.sweep,
                -c.sweep,
                flags,
                -c.tb_yaw,
                -c.ta_yaw,
            )
        )
    return result


@dataclass(frozen=True)
class Seed:
    """Knot scale, obstacle target, coupling, solve budget and yaw allocation.

    Positive window means start rotating on entry. A negative one places
    the yaw change at the far end. 'lock' freezes the straight in between.
    The optional launch tuple is measured in units of 1/128 m (except yaw).
    """

    step: float
    gap: float
    coupling: float
    iterations: int
    window: int | None = 0
    lock: bool = False
    launch: tuple = ()
    pressure: float = 1.0
    weights: tuple = BASE_WEIGHTS
    departure: tuple = ()


def refine(f, start, end, stage, path, seed):
    home = stage == STAGES[-1]
    if home:
        start, end, path = end, start, path[::-1]
    x, y, t = start
    fixed = [start]
    if seed.launch:
        pitch, shift, dx, drop, tilt = seed.launch
        unit = 1000.0 / 128
        x = f32(x * 0.001) * 1000
        y = f32((y + 0.000020) * 0.001) * 1000
        fixed = [
            (x, y, t),
            (x, y + (pitch - shift) * unit, t),
            (x, y + 2 * pitch * unit, t),
            (x + (dx if x < 1200 else -dx) * unit, y + (3 * pitch - drop) * unit, t + tilt),
        ]
        path = [fixed[-1][:2], *path[1:]]
    core = _subdivide(path, seed.step)[1:]
    n, m = len(fixed), len(core)
    if not m or not 3 <= n + m <= 25:
        return
    turn = wrap(end[2] - t)
    if abs(abs(turn) - pi) < 0.01:
        turn = -pi
    points = list(fixed)
    mask = [(0, 0, 0)] * n
    for i, (u, v) in enumerate(core, 1):
        window = seed.window
        if window is None:
            h = max(0.0, min(1.0, 0.5 + (i - 0.5 * m) * 0.5))
        elif window == 0:
            h = i / m
        elif window > 0:
            h = min(1.0, i / window)
        else:
            h = max(0.0, 1.0 + (m - i) / window)
        if i == m:
            h = 1.0
        freeze = seed.lock and h in (0.0, 1.0)
        points.append((u, v, t + turn * h))
        mask.append((int(i != m), int(i != m), int(i != m and not freeze)))
    sol, stats = optimize(
        f,
        points,
        mask,
        iterations=seed.iterations,
        gap=seed.gap,
        couple=seed.coupling,
        weights=seed.weights,
        obstacle_weight=seed.pressure,
    )
    if seed.launch:
        # Preserve a binary lattice for the first two spans that can split
        # several times against a side wall. The final sweep is re-certified.
        for k in range(n, len(sol) - 1):
            levels = 3 if k == n else 2 if k == n + 1 else 0
            quantum = 6 * 1000 * 2 ** (-22 + 3 * levels)
            p, q, angle = sol[k]
            sol[k] = (
                x + round((p - x) / quantum) * quantum,
                y + round((q - y) / quantum) * quantum,
                angle,
            )

    def bundle(control):
        curves = cardinal(control, depart=bool(seed.launch))
        if seed.departure and not home:
            curves[0] = replace(curves[0], departure=seed.departure)
        return reverse_home(curves) if home else curves

    # A large yaw derivative at a moving brake entry can leave a residual
    # angle after the last encoder sample. First clamp the final angular
    # control to its endpoint. This is a C2 cardinal boundary condition:
    # both the first and second angular derivatives vanish at the end.
    # Refit adjacent controls if the local clamp intersects a side wall.
    if not home and len(sol) > n + 2:
        u, v, w = sol[-2]
        if abs(sol[-1][2] - w) > 0.00036 * math.dist((u, v), sol[-1][:2]):
            pinned = list(sol)
            pinned[-2] = (u, v, sol[-1][2])
            yield bundle(pinned), stats
            freedom = list(mask)
            freedom[-2] = (*freedom[-2][:2], 0)
            fit, extra = optimize(
                f,
                pinned,
                freedom,
                iterations=24,
                gap=seed.gap,
                couple=seed.coupling,
                weights=seed.weights,
                obstacle_weight=seed.pressure,
            )
            yield bundle(fit), tuple(s + t for s, t in zip(stats, extra))
    yield bundle(sol), stats


def detours(stage, path):
    """Choose mesh density and which end can rotate in a long bypass."""
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    if stage == STAGES[-1]:
        if length > 3600.0:
            # Coarsen the net for a three-turn loop before allocating
            # additional cells near the end wall.
            if len(path) >= 5 and abs(path[1][0] - 1200.0) < 80.0:
                yield Seed(380.0, 28.0, 0.0, 90, 0, True, (11, 2, 9, 3, 0.0), 32.0, CROSS)
            yield Seed(405.0, 28.0, 0.005, 150, -3, False, (6, 2, 12, 6, 0.0), 12.0, SLIT)
            yield Seed(530.0, 42.0, 0.0, 150, -2, True, (8, 2, 12, 0, 0.0), 4.0, BYPASS)
            yield Seed(350.0, 24.0, 0.05, 40, 3, True, (10, 2, 0, 0, 0.0), 12.0, CROSS)
            yield Seed(530.0, 28.0, 0.0, 120, 3, False, (12, 2, 6, 0, 0.0), 12.0)
            yield Seed(455.0, 28.0, 0.01, 65, -3, False, (7, 3, 3, 6, 0.0), 16.0, SLIT)
        else:
            # A support immediately above the berth leaves no room for
            # rotation at the wall. Align the last several cells first.
            if len(path) >= 5 and abs(path[-2][0] - path[-1][0]) < 50.0:
                # The last two controls stay vertical. Shorten this pitch
                # so the spline keeps lateral reserve outside the berth.
                entry = (6, 1, 0, 3, 0.0)
                if path[-1][1] >= 300.0:
                    yield Seed(215.0, 21.0, 0.005, 150, -4, False, entry, 8.0, WIDE)
                yield Seed(360.0, 28.0, 0.001, 120, -3, False, entry, 16.0, BYPASS)
            if len(path) >= 5:
                yield Seed(420.0, 28.0, 0.0, 120, 3, False, (12, 2, 6, 0, 0.0), 12.0)
                yield Seed(
                    280.0,
                    42.0,
                    0.0,
                    65,
                    4,
                    True,
                    (7, 2, 12, 6, 0.0),
                    2.0,
                    (0.002, 0.00004, 0.0, 0.0, 0.004, 1.0, 0.0),
                )
                yield Seed(215.0, 21.0, 0.005, 150, -4, False, (10, 2, 0, 0, 0.0), 8.0, WIDE)
            yield Seed(250.0, 30.0, 0.05, 150, 4, False, (8, 2, 6, 0, 0.0), 12.0, WIDE)
            yield Seed(
                375.0,
                34.0,
                0.05,
                65,
                4,
                True,
                (7, 2, 12, 6, 0.0),
                12.0,
                (0.002, 0.00004, 0.0, 0.0, 0.004, 1.0, 0.0),
            )
            yield Seed(420.0, 34.0, 0.01, 150, 4, True, (7, 2, 9, 3, 0.0), 4.0, CROSS)
            yield Seed(410.0, 30.0, 0.001, 150, 0, True, (7, 2, 12, 6, 0.0), 32.0)
            yield Seed(248.0, 28.0, 0.005, 40, None, False, (10, 3, 6, 0, 0.0), 12.0)
            yield Seed(360.0, 28.0, 0.001, 120, -3, False, (10, 2, 0, 6, 0.0), 16.0, BYPASS)
    elif stage == STAGES[0]:
        if length > 4400.0:
            # One full perimeter. Keep the yaw fixed on most of the
            # circuit to reserve short cells for the sharp departure.
            yield Seed(580.0, 34.0, 0.0, 65, -2, True, (10, 3, 6, 0, 0.0), 8.0, SLIT)
            yield Seed(490.0, 30.0, 0.05, 65, -4, False, (10, 3, 6, 0, 0.0), 32.0, SLIT)
        if length > 1950.0:
            yield Seed(420.0, 28.0, 0.05, 120, 0, False, (7, 3, 3, 6, 0.0), 16.0, BYPASS)
            yield Seed(410.0, 30.0, 0.005, 120, -3, True, (8, 3, 12, 6, -0.1875), 32.0, SLIT)
            yield Seed(360.0, 30.0, 0.005, 65, 0, True, (7, 3, 3, 6, 0.0), 8.0, BYPASS)
        else:
            yield Seed(172.0, 28.0, 0.001, 40, 0, True, (8, 3, 12, 6, -0.1875), 2.0)
            yield Seed(248.0, 24.0, 0.05, 120, 4, False, (8, 2, 12, 0, 0.0), 8.0)
            yield Seed(410.0, 21.0, 0.005, 90, -3, True, (8, 3, 12, 6, -0.1875), 16.0)
            yield Seed(360.0, 30.0, 0.0, 120, 3, True, (7, 2, 12, 6, 0.0), 32.0, WIDE)
    elif length > 2500.0:
        if length > 4400.0:
            yield Seed(530.0, 34.0, 0.01, 65, -4, pressure=4.0, weights=CROSS)
            yield Seed(
                380.0,
                30.0,
                0.005,
                120,
                -4,
                pressure=4.0,
                weights=(0.00007, 0.000002, 0, 0, 0, 0.8, 0.0),
            )
        yield Seed(315.0, 30.0, 0.001, 150, 0, True, pressure=4.0, weights=WIDE)
        yield Seed(215.0, 24.0, 0.0, 90, pressure=4.0, weights=WIDE)
        yield Seed(375.0, 28.0, 0.01, 65, None, True, pressure=12.0, weights=WIDE)
        yield Seed(315.0, 30.0, 0.005, 150, pressure=2.0)
        yield Seed(215.0, 37.0, 0.05, 150, -4, pressure=4.0, weights=WIDE)
    else:
        yield Seed(248.0, 21.0, 0.05, 120, 4, pressure=4.0, weights=CROSS)
        yield Seed(120.0, 28.0, 0.0, 150, 0, True, pressure=16.0, weights=CROSS)


def alternatives(f, start, end, stage, path):
    """Independent warm starts for different visibility graph topologies."""
    fast = stage == STAGES[-1] and len(path) == 4
    if fast and path[-1][1] < 319.0 and abs(path[1][0] - 1200.0) < 80.0:
        # A low entrance off the median lane is often obstructed on
        # both sides. Spread yaw across the full approach initially.
        yield Seed(410.0, 30.0, 0.001, 150, 0, True, (7, 2, 12, 6, 0.0), 32.0)
    if fast and math.dist(path[-1], path[-2]) < 420:
        if abs(path[1][0] - 1200.0) >= 80.0:
            yield Seed(420.0, 34.0, 0.002, 100, 0, False, (6, 2, 24, 6, 0.0))
        elif end[0] > 1200:
            yield Seed(250.0, 37.0, 0.15, 40, 2, True, (9, 0, 6, 6, 0.0))
    if fast and end[0] > 1200 and math.dist(path[0], path[1]) < 120.0:
        yield Seed(280.0, 37.0, 0.05, 65, 2, False, (8, 2, 12, 0, 0.0))
    if f.layout["obstacles"] and (
        len(path) > 3 or (len(path) > 2 and stage in (STAGES[0], STAGES[-1]))
    ):
        if len(path) > 5 and stage not in (STAGES[0], STAGES[-1]):
            yield Seed(
                395.0,
                28.0,
                0.05,
                120,
                -3,
                pressure=16.0,
                weights=(0.002, 0.00005, 0.0, 0.0, 0.0, 0.1, 0.0),
            )
            if abs(path[1][0] - 1200) < 100.0:
                yield Seed(215.0, 37.0, 0.05, 150, -4, pressure=4.0, weights=WIDE)
        # A full perimeter may need 2–3 extra tube cells per bend.
        # Budget the net from the detour length as well as its turns.
        if stage == STAGES[-1] and (
            len(path) > 6 or (len(path) >= 6 and sum(map(math.dist, path, path[1:])) > 4400.0)
        ):
            yield Seed(
                650.0,
                26.0,
                0.02,
                100,
                0,
                False,
                (11, 2, 9, 3, 0.0),
                32.0,
                (0.001, 0.00001, 0.0, 0.0, 0.012, 0.1, 0.0),
            )
        yield from detours(stage, path)
    if stage == STAGES[0]:
        if len(path) == 2:
            if start[0] > 1200:
                yield Seed(
                    205.0,
                    38.0,
                    0.01,
                    25,
                    2,
                    False,
                    (6, 3, 6, -6, -0.1875),
                    departure=(3.0, 0.185, 267.0),
                )
                yield Seed(190.0, 26.0, 0.05, 65, 3, True, (7, 2, 18, -6, -0.1875))
            else:
                yield Seed(
                    220.0,
                    30.0,
                    0.05,
                    25,
                    3,
                    True,
                    (7, 4, 9, -3, -0.1875),
                    departure=(3.0, 0.185, 267.0),
                )
                yield Seed(250.0, 33.0, 0.05, 65, 0, False, (7, 3, 12, -6, 0.0))
            yield Seed(280.0, 37.0, 0.15, 40, None, False, (8, 2, 12, 0, 0.1875))
        else:
            if path[0][1] < 319.0:
                yield Seed(190.0, 37.0, 0.01, 40, 2, True, (7, 2, 9, 3, 0.0))
            if min(p[1] for p in path) < 215.0:
                # A shallow slit next to the south wall requires an aligned
                # lateral pass. Do not turn until on the far side.
                yield Seed(111.0, 22.0, 0.002, 66, -2, True, (6, 2, 9, 12, 0.0))
                yield Seed(140.0, 22.0, 0.002, 100, -2, True, (6, 2, 12, 12, 0.0))
            yield Seed(415.0, 37.0, 0.05, 40, -3, True, (10, 2, 0, 6, 0.0))
            yield Seed(207.0, 33.0, 0.05, 90, 2, False, (8, 2, 0, 0, 0.0))
            yield Seed(415.0, 37.0, 0.05, 65, 0, False, (8, 3, 3, -6, 0.1875))
    elif stage == STAGES[-1]:
        if len(path) > 5:
            # Long perimeter detours use a coarse position net, then the
            # corridor solver adds short spans only where needed.
            yield Seed(
                650.0,
                26.0,
                0.02,
                100,
                0,
                False,
                (11, 2, 9, 3, 0.0),
                32.0,
                (0.001, 0.00001, 0.0, 0.0, 0.012, 0.1, 0.0),
            )
        if abs(path[1][0] - 1200.0) < 80.0:
            if end[0] < 1200:
                yield Seed(220.0, 23.0, 0.002, 65, 0, False, (12, 3, 3, 0, 0.0))
            yield Seed(300.0, 33.0, 0.01, 40, 2, False, (12, 3, 6, 0, 0.1875))
        if len(path) > 4 and abs(path[1][0] - 1200.0) < 80.0:
            yield Seed(415.0, 37.0, 0.01, 65, 2, True, (9, 0, 3, 3, 0.0))
        if len(path) > 3 and math.dist(path[-1], path[-2]) < 420:
            yield Seed(420.0, 34.0, 0.002, 100, 0, False, (6, 2, 24, 6, 0.0))
        if end[0] > 1200 and abs(path[1][0] - 1200.0) < 80.0:
            yield Seed(280.0, 37.0, 0.05, 65, 2, False, (8, 2, 12, 0, 0.0))
            yield Seed(250.0, 37.0, 0.15, 40, 2, True, (9, 0, 6, 6, 0.0))
    elif len(path) > 3:
        if len(path) > 5:
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            if length > 3000.0:
                yield Seed(
                    395.0,
                    28.0,
                    0.05,
                    120,
                    -3,
                    pressure=16.0,
                    weights=(0.002, 0.00005, 0.0, 0.0, 0.0, 0.1, 0.0),
                )
            else:
                yield Seed(
                    180.0,
                    28.0,
                    0.004,
                    150,
                    pressure=5.0,
                    weights=(0.001, 0.000025, 0.0, 0.0, 0.0, 0.1, 0.0),
                )
            yield Seed(
                195.0,
                26.0,
                0.02,
                150,
                2,
                pressure=12.0,
                weights=(0.003, 0.0001, 0.0, 0.0, 0.004, 1.0, 0.0),
            )
        if in_channel(*mix(path[0], path[1], 0.5)):
            yield Seed(190.0, 37.0, 0.05, 65, None)
        yield Seed(220.0, 33.0, 0.05, 40, 3)
        yield Seed(190.0, 37.0, 0.05, 65, None)
        yield Seed(290.0, 33.0, 0.05, 65, -3, True)
        yield Seed(330.0, 34.0, 0.01, 70, 2, True)


def pinch_guides(field, start, end, stage):
    """Warm starts for a slit against the south wall or a rotated crossing.

    An axis-aligned visibility graph can be disconnected even when a rotated
    vehicle fits. Connect to two mouths independently. Vary the control
    density around the inner corner and retain only certified full sweeps.
    """
    home = stage == STAGES[-1]
    launch = stage == STAGES[0]
    a = (start[0], 285.0) if launch else start[:2]
    b = (end[0], 285.0) if home else end[:2]
    if home or launch:
        docks = field.layout["docks"]
        board = field.layout["qr"]
        xq = board["center_x_mm"]
        side = 1 if (b[0] if home else a[0]) > xq else -1
        for _, (x0, y0, x1, _), _ in field.solids[8:]:
            if not (296.0 < y0 < 440.0 and 0.0 < side * ((x0 + x1) * 0.5 - xq) < 800.0):
                continue
            edge = xq + side * (board["width_mm"] / 2 + 140.0)
            far = (x1 if side > 0 else x0) + side * 190.0
            if not 155.0 < far < 2245.0 or (far - edge) * side < 40.0:
                continue
            if home:
                x = docks["rough_x_mm" if side > 0 else "raw_x_mm"]
                base = [a, (x, a[1]), (x, 310.0), (xq, docks["bottom_y_mm"] - 40.0)]
                seed = Seed(380.0, 24.0, 0.05, 150, 3, True, (8, 2, 12, 0, 0.0), 32.0, BYPASS)
            else:
                seed = Seed(209.0, 42.0, 0.01, 65, 0, False, (8, 2, 12, 0, 0.0), 4.0, ANCHOR)
            for y in (y0 / 2, y0 / 2 + 4.0, y0 / 2 - 4.0):
                path = base + [(edge, y), (far, y), b] if home else [a, (far, y), (edge, y), b]
                yield path, seed

    center = (1200.0, 1200.0)
    mouths = [(1200.0, 900.0), (1500.0, 1200.0), (1200.0, 1500.0), (900.0, 1200.0)]
    routes = {}

    def reach(origin, dest):
        key = origin, dest
        if key not in routes:
            try:
                routes[key] = visibility(field, origin, dest, 10.0)
            except ValueError:
                routes[key] = None
        return routes[key]

    for u, v in zip(mouths, mouths[1:] + mouths[:1]):
        t = atan2(*vec(u, v)[::-1])
        mid = mix(u, v, 0.5)
        if (
            max(field.sample(*mix(center, mid, d / 150.0), t).distance for d in (50.0, 70.0, 90.0))
            < 8.0
        ):
            continue
        for first, last in ((u, v), (v, u)):
            left = reach(a, first)
            if not left:
                continue
            right = reach(last, b)
            if not right:
                continue
            full = left + [center] + right

            def collinear(x, y, z):
                return abs(wrap(atan2(*vec(x, y)[::-1]) - atan2(*vec(y, z)[::-1]))) < 0.1

            near = left[:-1] if collinear(left[-2], first, center) else left
            far = right[1:] if collinear(center, last, right[1]) else right
            coarse = near + [center] + far
            length = sum(map(math.dist, full, full[1:]))
            if home:
                yield coarse, Seed(370.0, 37.0, 0.0, 50, 6, False, (11, 2, 9, 3, 0.0), 4.0, ANCHOR)
                yield coarse, Seed(405.0, 37.0, 0.05, 90, None, False, (9, 0, 3, 3, 0.0), 4.0, WIDE)
            elif launch:
                for seed in detours(stage, coarse):
                    yield coarse, seed
            elif length < 2050.0:
                yield coarse, Seed(172.0, 24.0, 0.005, 65, 0, True, pressure=32.0)
                yield full, Seed(135.0, 28.0, 0.005, 120, pressure=12.0)
            elif length < 4100.0:
                arc = (
                    near
                    + [mix(center, x, 70.0 / math.dist(center, x)) for x in (near[-1], far[0])]
                    + far
                )
                yield arc, Seed(420.0, 28.0, 0.0, 90, -4, pressure=12.0, weights=SLIT)
                yield arc, Seed(250.0, 28.0, 0.05, 90, 0, True, pressure=4.0, weights=WIDE)
                yield full, Seed(375.0, 28.0, 0.05, 40, pressure=12.0, weights=WIDE)
            else:
                yield full, Seed(350.0, 30.0, 0.005, 40, pressure=2.0, weights=ANCHOR)
                yield full, Seed(310.0, 24.0, 0.005, 90, 0, True, pressure=12.0)


def shallow_exit(field, start, end, path, *, mode="both"):
    """Protected vertical lead followed by a low lateral translation.

    The first seven B-spline controls hold the vehicle upright. A short
    cab-side opening can require returning toward the wall before yawing.
    Fit the rest of the curve only after clearing the far support.
    """
    channel = [p for p in path[1:-1] if p[1] < 190.0]
    if not channel or math.dist(channel[0], start[:2]) > 280.0:
        return
    x = f32(start[0] * 0.001) * 1000.0
    y = f32((start[1] + 0.000020) * 0.001) * 1000.0
    unit = 1000.0 / 128
    sign = 1 if x < end[0] else -1
    extent = max(sign * (p[0] - x) for p in channel)
    clear = 3.0 * math.ceil((extent + 40.0) / (3.0 * unit))
    if not 30.0 <= clear <= 96.0:
        return
    # Estimate the usable rise above the berth from the lowest support.
    # Snap to the dyadic lattice, so small corner splits remain consistent
    # after float32 serialization. A longer upright lead distributes the
    # translation reversal over fewer, broader cells.
    height = (min(p[1] for p in channel) - y) / unit
    preferred = min(2.75, max(1.75, 2.0 + 0.25 * round(height - 2.0)))
    seeds = []
    if mode != "short" and clear >= 42.0:
        seeds.append((1, 14, 12, 3, 15, 1, 36, preferred))
    if mode != "long":
        seeds.extend((1, 8, 9, 2, 15, 2.5, 24, rise) for rise in (2.0, 1.75, 2.125))
    for lead, crest, dx, dy, shoulder, delta, distance, rise in seeds:
        control = (
            (0, 0),
            (0, lead),
            (0, crest),
            (dx, dy),
            (shoulder, delta),
            (distance, rise),
            (clear, rise),
        )
        pts = [(x + sign * i * unit, y + j * unit, start[2]) for i, j in control]
        mask = [(0, 0, 0)] * len(pts)
        core = _subdivide([pts[-1][:2], end[:2]], 110.0)[1:]
        for k, node in enumerate(core, 1):
            # Zero the final yaw derivative for a stable QR stop.
            tail = k >= len(core) - 1
            t = end[2] if tail else start[2] + wrap(end[2] - start[2]) * k / len(core)
            pts.append((*node, t))
            mask.append((int(k != len(core)), int(k != len(core)), int(not tail)))
        sol, stats = optimize(
            field, pts, mask, iterations=65, gap=30.0, couple=0.01, obstacle_weight=4.0
        )
        yield cardinal(sol, depart=True), stats


def outer_return(field, start, end, stage, path):
    # On the west side translation reverses relative to the body.
    # Seed the change of heading in the wider half of the bend.
    west = end[0] < 1200.0
    pts, mask = _seeds(field, start, end, stage, path, 249.0 if west else 195.0)
    if west:
        pts = [
            (
                x,
                y,
                pi
                - 0.5
                * pi
                * min(1.0, max(0.0, (start[1] - y + max(0.0, 750.0 - x) * 0.35) / 600.0)),
            )
            if m[0]
            else (x, y, t)
            for (x, y, t), m in zip(pts, mask)
        ]
    if 3 <= len(pts) <= 25:
        sol, stats = optimize(
            field,
            pts,
            mask,
            gap=34.0 if west else 23.0,
            couple=0.105 if west else 0.035,
            iterations=85 if west else 68,
            weights=(0.08, 0.00014, 0.002, 0.08, 0.006, 1.0, 0.00011)
            if west
            else (0.045, 0.0006, 0.003, 0.01, 0.1, 0.45, 0.00025),
        )
        yield cardinal(sol, home=True), stats


def corner_seed(field, start, end, path):
    """Warm start a free SE(2) solve at an orthogonal visibility vertex.

    No arcs are emitted here. Fit a net in the basis of the two guide
    directions, allocating more knots to the turn. All intermediate
    coordinates and both endpoint tangents remain optimization variables.
    The available approach length and the clearance at each end determine
    whether the search should prioritize outward motion or yaw spreading.
    """
    if len(path) != 3:
        return
    a, b, c = path
    first, second = vec(a, b), vec(b, c)
    la, lb = hypot(*first), hypot(*second)
    if min(la, lb) < 580.0 or max(la, lb) > 1320.0 or in_channel(*b):
        return
    U = tuple(v / la for v in first)
    V = tuple(v / lb for v in second)
    turn = wrap(end[2] - start[2])
    if (
        abs(U[0] * V[0] + U[1] * V[1]) > 0.001
        or abs(turn - atan2(U[0] * V[1] - U[1] * V[0], 0.0)) > 0.001
    ):
        return
    # Leave extremely confined or irregular guides to the detour solver.
    entry = field.sample(*start).distance
    exit_gap = field.sample(*end).distance
    if min(entry, exit_gap) < 11.8:
        return
    if max(entry, exit_gap) < 32.0:
        n, delta, radius, warp = 13, 0.0, 600.0, 0.30
        weights = (0.012, 0.0006, 0.006, 0.001, 0.12, 1.0, 0.0008)
        couple, gap, pressure, iterations, target = 0.001, 17.0, 128.0, 90, (320.0, 2.0, 0.565)
    elif entry < 32.0:
        n, delta, radius, warp = 14, 40.0, 650.0, 0.20
        weights = (0.005, 0.0006, 0.025, 0.0015, 0.12, 2.0, 0.00035)
        couple, gap, pressure, iterations, target = 0.05, 17.0, 32.0, 150, (320.0, 3.0, 0.625)
    else:
        n, delta, radius, warp = 11, 0.0, 600.0, 0.23
        weights = (0.012, 0.00008, 0.002, 0.06, 0.2, 2.0, 0.00005)
        couple, gap, pressure, iterations, target = 0.01, 18.0, 16.0, 150, (320.0, 5.0, 0.62)
    x = tuple(v + delta * (u - w) for v, u, w in zip(b, U, V))
    r = min(radius, la + delta - 60.0, lb + delta - 60.0)
    p = tuple(t - r * u for t, u in zip(x, U))
    q = tuple(t + r * v for t, v in zip(x, V))
    before, after = math.dist(a, p), math.dist(c, q)
    bend = pi * r * 0.5
    L = before + bend + after
    corr = r + (L / n) ** 2 / (6 * r)
    initial = []
    for i in range(n + 1):
        frac = i / n
        h = (frac + warp * sin(math.tau * frac) / math.tau) * L
        v = (h - before) / bend
        if v < 0:
            pt, theta = mix(a, p, h / before), start[2]
        elif v > 1:
            pt, theta = mix(q, c, (h - before - bend) / after), start[2] + turn
        else:
            ang = pi * 0.5 * v
            pt = tuple(
                t + r * (j - k) + corr * (sin(ang) * k - cos(ang) * j) for t, k, j in zip(x, U, V)
            )
            theta = start[2] + turn * v
        initial.append((*pt, theta))
    initial[0] = start
    initial[-1] = (*end[:2], start[2] + turn)
    free = [(0, 0, 0)] + [(1, 1, 1)] * (n - 1) + [(0, 0, 0)]
    opt, stats = optimize(
        field,
        initial,
        free,
        gap=gap,
        couple=couple,
        iterations=iterations,
        weights=weights,
        obstacle_weight=pressure,
        bend=target,
    )
    if stats[-1] >= 11.85:
        yield cardinal(opt), stats


def _on_path(field, start, end, stage, path, *, wall=False):
    if (
        stage.startswith("ROUGH")
        and len(path) > 2
        and max(abs(y - 1200) for _, y in path) < 110.0
        and all(a[0] >= b[0] for a, b in zip(path, path[1:]))
    ):
        for variant in (1, 0):
            branch = throat(field, start, end, variant, path)
            if branch:
                yield branch
    if stage == STAGES[0] and len(path) >= 3:
        if wall:
            # Keep the more abrupt short reversal as a last resort.
            yield from shallow_exit(field, start, end, path, mode="long")
            yield from _wall_depart(field, start, end)
        yield from shallow_exit(field, start, end, path, mode="short" if wall else "both")
    perimeter = (
        stage == STAGES[-1]
        and len(path) == 4
        and path[1][0] == field.layout["docks"]["rough_x_mm" if end[0] < 1200 else "raw_x_mm"]
    )
    if perimeter:
        yield from outer_return(field, start, end, stage, path)
    seen = set()
    if stage.startswith(("RAW", "STORAGE")):
        yield from corner_seed(field, start, end, path)
    later = []
    for seed in alternatives(field, start, end, stage, path):
        if seed not in seen:
            seen.add(seed)
            for option in refine(field, start, end, stage, path, seed):
                end_span = option[0][-1]
                if (
                    end_span.h > 60.0
                    and abs(end_span.tb_yaw) > 0.00036 * math.hypot(*end_span.tb)
                    and len(later) < 3
                ):
                    later.append(option)
                else:
                    yield option
            if len(later) == 3:
                yield from later
                later = []
    yield from later
    if len(path) == 2 and stage.startswith("ROUGH") and abs(start[1] - end[1]) < 0.001:
        return
    if (
        len(path) == 3
        and math.dist(path[1], (1200.0, 1200.0)) < 50.0
        and stage not in (STAGES[0], STAGES[-1])
    ):
        for spacing in (105.0, 96.0, 88.0):
            branch = crossing(field, start, end, path[1], spacing)
            if branch:
                yield branch
    if stage == STAGES[0]:
        for dx, bias in ((93.75, 0.0), (140.625, 0.0), (187.5, -0.375)):
            if len(path) < 9:
                try:
                    yield berth(field, start, end, path, advance=dx, bias=bias)
                except ValueError:
                    continue
        return
    if stage == STAGES[-1]:
        if not perimeter:
            yield from outer_return(field, start, end, stage, path)
    elif len(path) >= 3:
        pts, mask = _seeds(field, start, end, stage, path, 171.0)
        if 3 <= len(pts) <= 25:
            confined = min(field.sample(*p).distance for p in (start, end)) < 30.0
            sol, stats = optimize(
                field,
                pts,
                mask,
                iterations=68,
                gap=29.0 if confined else 26.0,
                couple=0.08 if confined else 0.06,
                weights=CONFINED_WEIGHTS if confined else BEND_WEIGHTS,
            )
            curves = cardinal(sol)
            fine = []
            for c in curves:
                if abs(c.sweep) > 0.36 and c.h > 145:
                    fine.extend((c.span(0, 0.5), c.span(0.5, 1.0)))
                else:
                    fine.append(c)
            if len(fine) > len(curves) and len(fine) <= 24:
                yield fine, stats
            yield curves, stats
    for space, target in ((255.0, 23.0), (195.0, 26.0), (146.0, 28.0)):
        pts, mask = _seeds(field, start, end, stage, path, space)
        if len(pts) > 25:
            continue
        couple = 0.010 if stage == STAGES[-1] else (0.25 if space == 255.0 else 0.055)
        sol, stats = optimize(field, pts, mask, gap=target, couple=couple, iterations=35)
        yield cardinal(sol, stage in (STAGES[0], FLY), stage == STAGES[-1]), stats


def _apertures(field, start, end):
    """Support-aligned passages omitted by the two axis-aligned graph layers.

    At a round obstacle and a box corner, align the short side of the
    footprint with the normal from the nearest point of the box to the
    circle centre. At least 9.7 mm remains on each side in the straight
    section. The approach and exit still require full-curve certification.
    """
    for _, (l, b, r, t), radius in field.solids:
        if not radius:
            continue
        cx, cy = (l + r) / 2, (b + t) / 2
        for _, (x0, y0, x1, y1), other in field.solids:
            if other:
                continue
            x, y = min(x1, max(x0, cx)), min(y1, max(y0, cy))
            dx, dy = cx - x, cy - y
            dist = hypot(dx, dy)
            opening = dist - radius
            if not 299.5 <= opening <= 327.0:
                continue
            nx, ny = dx / dist, dy / dist
            tx, ty = -ny, nx
            if tx * (end[0] - start[0]) + ty * (end[1] - start[1]) < 0:
                tx, ty = -tx, -ty
            x += nx * opening / 2
            y += ny * opening / 2
            before = (x - start[0]) * tx + (y - start[1]) * ty
            after = (end[0] - x) * tx + (end[1] - y) * ty
            if min(before, after) < 280:
                continue
            h = start[2] + wrap(atan2(ty, tx) - start[2])
            if abs(h - start[2]) > pi * 0.75 or abs(wrap(end[2] - h)) > pi * 0.75:
                continue
            yield x, y, h


def _bridge(field, start, end):
    def free(p, q, count):
        return [
            (
                p[0] + (q[0] - p[0]) * j / (count + 1),
                p[1] + (q[1] - p[1]) * j / (count + 1),
                p[2] + wrap(q[2] - p[2]) * j / (count + 1),
            )
            for j in range(1, count + 1)
        ]

    fix, move = (0, 0, 0), (1, 1, 1)
    for x, y, h in _apertures(field, start, end):
        for pitch, pre, post in ((72.0, 4, 2), (80.0, 6, 3), (68.0, 6, 2)):
            line = [(x + cos(h) * pitch * j, y + sin(h) * pitch * j, h) for j in range(-3, 4)]
            target = (*end[:2], h + wrap(end[2] - h))
            pts = [start, *free(start, line[0], pre), *line, *free(line[-1], target, post), target]
            mask = [fix, *([move] * pre), *([fix] * len(line)), *([move] * post), fix]
            pts[-2] = (*pts[-2][:2], target[2])
            mask[-2] = (1, 1, 0)
            sol, stats = optimize(
                field, pts, mask, iterations=80, gap=30.0, couple=0.0, obstacle_weight=16.0
            )
            curves = cardinal(sol)
            for i in range(pre, pre + len(line) + 1):
                curves[i] = replace(curves[i], ceiling=0.10, aperture=True)
            yield curves, stats


def _wall_depart(field, start, end):
    """Search the transverse gap above a near-berth obstruction.

    The centre-point visibility graph can only see a very low passage
    below the obstacle. Add the other homotopy through the outer wall,
    the station bay and the median. Keep the vehicle upright until it
    reaches the crossing. Fit the free section against *all* solids.
    """
    half = template()["size_mm"] / 2
    west = start[0] < half
    sign = 1 if west else -1
    x = f32(start[0] * 0.001) * 1000.0
    y = f32((start[1] + 0.000020) * 0.001) * 1000.0
    h = start[2]
    tt = field.layout["turntable"]
    station = (
        template()["stations"]["rough"]["rect"][1]
        if west
        else tt["center_y_mm"] - 0.5 * tt["diameter_mm"]
    )
    tops = [
        top
        for _, (left, bottom, right, top), _ in field.solids
        if y < bottom < y + 260.0
        and top + 340.0 < station
        and 0.0 < sign * ((left + right) * 0.5 - x) < 565.0
    ]
    if not tops:
        return
    entry = field.layout["docks"]["rough_x_mm" if west else "raw_x_mm"]
    # Leave additional room around the protruding west station. The
    # alternate seed explores a shorter transverse transfer. The fixed
    # controls give an exactly vertical launch after the cardinal blend.
    profiles = (
        (
            (0.0, 153.0, 10.0, 164.0, 0.28, 10.0, -25.0, 25.0, 50, 6.0, BASE_WEIGHTS),
            (0.0, 153.0, 10.0, 110.0, 0.35, 20.0, -5.0, 25.0, 65, 6.0, BASE_WEIGHTS),
        )
        if west
        else (
            (-30.0, 163.0, 25.0, 125.0, 0.43, 5.0, 8.0, 30.0, 30, 15.0, BASE_WEIGHTS),
            (-20.0, 170.0, 20.0, 164.0, 0.43, 20.0, 8.0, 30.0, 18, 15.0, BYPASS),
        )
    )
    for shift, lead, dx, radius, cap, wide, delta, gap, iterations, rise, weights in profiles:
        lane = (station + max(tops)) * 0.5 + shift
        along = entry + sign * wide
        cy = half + rise
        u = sign * radius
        nodes = [
            (x, y, h),
            (x, y + lead, h),
            (x, y + 2 * lead, h),
            (x + sign * dx, lane - delta, h),
            (along, lane + delta, h),
            (along, (lane + cy) * 0.5, h),
            (along, cy, h),
            (along + sign * 255.0, cy, h),
            (half - 2 * u, cy, h),
            (half - u, cy, h),
            (half, cy, h * 0.5),
            (half, cy - radius, 0.0),
            (half, cy - 2 * radius, 0.0),
            ((half + end[0]) * 0.5, (cy - 2 * radius + end[1]) * 0.5, 0.0),
            end,
        ]
        free = [
            (int(4 <= i <= 13), int(4 <= i <= 13), int(9 <= i <= 11)) for i in range(len(nodes))
        ]
        net, stats = optimize(
            field,
            nodes,
            free,
            iterations=iterations,
            gap=gap,
            couple=0.01,
            obstacle_weight=16.0,
            weights=weights,
        )
        cc = cardinal(net, depart=True)
        yield [replace(c, ceiling=cap) if j <= 2 else c for j, c in enumerate(cc)], stats


def _wall_return(field, start, end):
    """Fit the final vertical slit and offset past a near-berth fixture.

    Use the centre of the transverse opening between the blocking object
    and the processing station. Keep the final heading upright. The rest
    of the perimeter is free to translate and turn.
    """
    if end[0] >= 1200.0:
        return
    x, y, h = end
    anchor = field.layout["docks"]["rough_x_mm"]
    _, south, _, north = template()["stations"]["rough"]["rect"]
    for _, (l, b, r, t), _ in field.solids:
        if not (299.5 <= l < 332.0 and b > y and t + 340 < south):
            continue
        mid = (south + t) / 2
        shoulder = t + 144.0
        offset = min(3.0, max(0.0, l * 0.5 - x))
        controls = [
            end,
            (x, y + 75.0, h),
            (x, y + 150.0, h),
            (x + offset, (y + 150.0 + shoulder) / 2, h),
            (x + offset, shoulder, h),
            (x + 5.0, mid - 12.0, h),
            (anchor + 5.0, mid + 12.0, h),
            (anchor, south + 20.0, h),
        ]
        mask = [(0, 0, 0)] * 7 + [(1, 1, 0)]
        path = [controls[-1][:2], (anchor, north + 120.0), (anchor, start[1]), start[:2]]
        for u, v in _subdivide(path, 337.0)[1:]:
            angle = start[2] - pi * 0.5 * min(
                1.0, max(0.0, (start[1] - v + max(0.0, 750.0 - u) * 0.35) / 600.0)
            )
            controls.append((u, v, angle))
            mask.append((1, 1, int(v > north + 10.0)))
        if len(controls) > 25:
            continue
        controls[-1] = start
        mask[-1] = (0, 0, 0)
        sol, stats = optimize(
            field, controls, mask, iterations=65, gap=35.0, couple=0.02, weights=WIDE
        )
        cc = reverse_home(cardinal(sol, depart=True))
        yield (
            [
                replace(c, ceiling=0.13, aperture=True) if c.a[1] <= shoulder + 200.0 else c
                for c in cc
            ],
            stats,
        )


def proposals(field, start, end, stage):
    if stage.startswith("ROUGH"):
        for i in (3, 1, 0, 2):
            option = throat(field, start, end, i)
            if option:
                yield option
    deferred = None
    for path_index, path in enumerate(topologies(field, start, end, stage)):
        if not path_index and field.layout["obstacles"]:
            # When the conservative graph wraps around a second island,
            # probe the approved 8 mm layer before refining a long detour.
            # A short upright launch leaves room for the lateral transfer.
            if stage == STAGES[0] and len(path) >= 6:
                try:
                    direct = visibility(field, path[0], end[:2], 8.0)
                except ValueError:
                    direct = None
                if direct and len(direct) < len(path):
                    for seed in (
                        Seed(400.0, 31.0, 0.0, 60, None, True, (6, 0, 3, 0, 0.012), 16.0, BYPASS),
                        Seed(540.0, 36.0, 0.01, 100, -2, True, (5, 0, 6, 0, 0.0), 4.0, CROSS),
                    ):
                        yield from refine(field, start, end, stage, direct, seed)
            if stage == STAGES[-1] and len(path) >= 4 and path[-1][1] < 300.0:
                # A fixture above the berth shortens the vertical throat.
                # Compare the first seed from each heading layer before
                # spending the full iteration budget in the first layer.
                for side in oriented_guides(field, start, end, stage):
                    if len(side) >= 3:
                        seed = next(alternatives(field, start, end, stage, side), None)
                        if seed:
                            yield from refine(field, start, end, stage, side, seed)
        # A low first support, or one within a half-length of the
        # centre, leaves little distance for reversing the translation.
        # Otherwise retain the simpler near-side topology first.
        near = (
            stage == STAGES[0]
            and len(path) >= 3
            and (path[1][1] < 190.0 or math.dist(path[1], start[:2]) < 145.0)
        )
        choices = _on_path(field, start, end, stage, path, wall=not path_index and near)
        # When a blocked median forces a long detour, try both sides
        # of the central islands before densely solving the first one.
        # Retain all the original alternatives as fallbacks.
        if (
            stage.startswith("ROUGH")
            and len(path) > 3
            and sum(map(math.dist, path, path[1:])) > 2500.0
        ):
            for _ in range(3):
                candidate = next(choices, None)
                if candidate is None:
                    break
                yield candidate
            if deferred is not None:
                yield from deferred
            deferred = choices
        else:
            yield from choices
    if deferred is not None:
        yield from deferred
    if field.layout["obstacles"]:
        if stage == STAGES[0]:
            yield from _wall_depart(field, start, end)
            # The first upright guide may be behind a nearby obstacle.
            # Move only the search guide. The launch pose is immutable.
            for height in (220.0, 190.0, 245.0, 165.0):
                try:
                    path = visibility(field, (start[0], height), end[:2], 8.0)
                except ValueError:
                    continue
                yield from _on_path(field, start, end, stage, path)
        elif stage == STAGES[-1]:
            yield from _wall_return(field, start, end)
        else:
            yield from _bridge(field, start, end)
        for path, seed in pinch_guides(field, start, end, stage):
            yield from refine(field, start, end, stage, path, seed)


def connect(field, start, end, stage):
    for curves, _ in proposals(field, start, end, stage):
        try:
            for c in curves:
                certify(field, c)
            return curves
        except ValueError:
            pass
    raise ValueError(f"{stage} 无通过连续扫掠的轨迹")
