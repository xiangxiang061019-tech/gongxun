"""Analytical robot footprint. No discretized map is used in any query."""

from __future__ import annotations

import ctypes as C
import math
import os
from pathlib import Path
from typing import NamedTuple

from .field_layout import shapes, template, load_layout, validate_layout

D = C.c_double
P = C.POINTER(D)


def _bind():
    path = os.environ.get("R1_FIELD_LIB")
    if not path:
        path = next(Path(__file__).parent.glob("_field*.so"), None)
    if not path:
        raise RuntimeError("Field kernel missing. Run build.bash or deploy/native.py")
    lib = C.CDLL(str(Path(path).resolve()))
    lib.r1_sdf.argtypes = [P, C.c_int, D, D, D, D, P]
    lib.r1_sdf.restype = None
    lib.r1_clear.argtypes = [P, C.c_int, D, D, D, D, D, D]
    lib.r1_clear.restype = D
    lib.r1_corridor.argtypes = [P, C.c_int, D, P, P]
    lib.r1_corridor.restype = C.c_int
    lib.r1_certify.argtypes = [P, C.c_int, D, P, D, P]
    lib.r1_certify.restype = C.c_int
    lib.r1_visible.argtypes = [P, C.c_int, D, D, D, D, D, D, D]
    lib.r1_visible.restype = D
    lib.r1_graph.argtypes = [P, C.c_int, D, C.c_int, P, D, C.c_int, C.c_int, C.POINTER(C.c_int)]
    lib.r1_graph.restype = C.c_int
    lib.r1_optimize.argtypes = [P, C.c_int, D, C.c_int, P, P, C.c_int, D, D, P, P]
    lib.r1_optimize.restype = C.c_int
    # Bind once, before independent legs share this immutable field.
    V, I = C.c_void_p, C.c_int
    lib.reach.argtypes = [I] + [V] * 5 + [D, V, V]
    lib.reach.restype = I
    lib.r1_mesh.argtypes = [V, I, D, V, D, I] + [V] * 5
    lib.r1_mesh.restype = I
    lib.r1_support_ahead.argtypes = [V, D]
    lib.r1_support_ahead.restype = D
    lib.r1_barrier_limit.argtypes = [V, D, D, D, D]
    lib.r1_barrier_limit.restype = D
    lib.r1_project.argtypes = [I] + [V] * 3
    lib.r1_project.restype = I
    return lib


class Sample(NamedTuple):
    distance: float
    dx: float
    dy: float
    dyaw: float
    obstacle: str


class FieldSDF:
    """Inputs x,y in mm and CCW yaw in rad; inside solids is negative."""

    def __init__(self, layout=None):
        self.layout = load_layout() if layout is None else validate_layout(layout)
        geo = template()
        self.size = geo["size_mm"]
        entries = [(f"block{i}", box, 0) for i, box in enumerate(geo["no_drive"])]
        entries.extend((key, geo["stations"][key]["rect"], 0) for key in ("rough", "storage"))
        entries.extend(shapes(self.layout))
        self.solids = entries
        self.labels = [k for k, *_ in entries] + ["north", "south", "east", "west"]
        flat = []
        for _, (x0, y0, x1, y1), r in entries:
            flat.extend(((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, r))
        self.native = _bind()
        self.args = ((D * len(flat))(*flat), len(entries), self.size)

    def sample(self, x, y, yaw):
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            raise ValueError("nonfinite pose")
        out = (D * 5)()
        self.native.r1_sdf(*self.args, x, y, yaw, out)
        return Sample(out[0], out[1], out[2], out[3], self.labels[int(out[4])])

    def clear(self, x, y, yaw, dx, dy):
        norm = math.hypot(dx, dy)
        if not (norm > 0 and math.isfinite(norm + x + y + yaw)):
            raise ValueError("invalid clearance ray")
        return self.native.r1_clear(*self.args, x, y, yaw, dx / norm, dy / norm)

    def corridor(self, x, y, yaw, tangent):
        nx, ny = -math.sin(tangent), math.cos(tangent)
        span = 145 * abs(math.sin(yaw - tangent)) + 140 * abs(math.cos(yaw - tangent))
        return (span + self.clear(x, y, yaw, nx, ny), span + self.clear(x, y, yaw, -nx, -ny))

    def tube(self, curve, left, right):
        """Conservative continuous minimum to 0.18 mm, rounded down again on the wire."""
        c = curve
        g = (D * 12)(*c.vector())
        sides = (D * 2)(left, right)
        if not self.native.r1_corridor(*self.args, g, sides):
            raise ValueError("本段无法证实连续走廊宽度")
        return tuple(sides)

    def visible(self, a, b, yaw, margin=0.0):
        """Certify the whole straight by a Lipschitz subdivision including ends."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if not length:
            return self.sample(*a, yaw).distance >= margin
        if self.clear(*a, yaw, dx, dy) <= length:
            return False
        s = 0.0
        while True:
            gap = self.sample(a[0] + dx * s, a[1] + dy * s, yaw).distance - margin
            if gap <= 1e-5:
                return False
            if gap >= (1 - s) * length:
                return True
            s += gap / length
