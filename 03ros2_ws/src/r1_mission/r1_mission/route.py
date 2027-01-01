"""Immutable preplanned legs, independent of every OPS zero and map binding."""

from dataclasses import dataclass
from .field_sdf import FieldSDF
from .field_layout import revision
from .spline import stops
from .toppra import solve_routes
from .arm_limits import near_endpoint


@dataclass(frozen=True)
class Route:
    zone: int
    scale: float
    field: FieldSDF
    points: tuple
    legs: tuple
    key: str
    document: dict
    flyby: object = None

    def launch(self, cfg, state):
        if self.flyby is not None and cfg.flyby_qr and at_qr_view(cfg, state):
            return self.flyby
        return self.legs[0]


def at_qr_view(cfg, state):
    p = cfg.qr_view
    if not p or not 0 <= p.x <= 5.0 or p.z < cfg.r_safe_z:
        return False
    if not -50 <= state["x_cmm"] <= 500 or state["z_cmm"] < round(cfg.r_safe_z * 100):
        return False
    return all(
        near_endpoint(cfg, k, getattr(p, k), state[name], tol)
        for k, name, tol in (("z", "z_cmm", 35), ("x", "x_cmm", 35), ("r", "r_cdeg", 30))
    )


def preview(layout, zone=1, scale=1.0, *, flyby_qr=True):
    if type(zone) != int or zone not in (1, 2) or not 0.50 <= scale <= 1.0:
        raise ValueError("请选择启停区及 50% 至 100% 的速度")
    scale = round(float(scale), 4)
    field = FieldSDF(layout)
    points = tuple(stops(field.layout, zone))
    if type(flyby_qr) is not bool:
        raise ValueError("飞越扫码开关无效")
    legs, combined, why = solve_routes(field, zone, scale, include_fly=flyby_qr)
    key = f"{zone}-{scale:.4f}-{revision(field.layout)[:16]}-{'F' if flyby_qr else 'S'}"

    def polyline(leg):
        path = []
        for p in leg.segments:
            count = min(32, max(2, round(p.length * 33)))
            path.extend([[round(q, 2) for q in p.curve.at(i / count)[:2]] for i in range(count)])
        return path + [list(leg.segments[-1].curve.b)]

    doc = dict(
        zone=zone,
        speed_scale=scale,
        route_revision=key,
        size_mm=field.size,
        solids=field.solids,
        points=points,
        layout=field.layout,
        legs=[
            dict(
                stage=leg.stage,
                seconds=leg.seconds,
                path=polyline(leg),
                gap_mm=min(p.clearance_mm for p in leg.segments),
                segments=len(leg.segments),
            )
            for leg in legs
        ],
    )
    doc["flyby_qr"] = flyby_qr
    doc["qr_fallback"] = dict(stage="QR_SCAN", point=points[1], radius_mm=55.0, reason=why)
    doc["flyby"] = None
    if combined:
        lane = next(s for s in combined.segments if s.curve.scan)
        doc["flyby"] = dict(
            stage=combined.stage,
            seconds=combined.seconds,
            segments=len(combined.segments),
            path=polyline(combined),
            window=[lane.curve.a, lane.curve.b],
            window_s=lane.seconds,
            speed_mps=lane.v_peak,
            trigger_mm=450,
            gap_mm=min(s.clearance_mm for s in combined.segments),
        )
    return Route(zone, scale, field, points, legs, key, doc, combined)
