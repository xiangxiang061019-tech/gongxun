"""Parity with the archived V3.1 radial sampler, before any Python state update."""

import csv
import json
import ctypes as C
from hashlib import sha256
from itertools import product
import os
import struct
from pathlib import Path
import time

import numpy as np
from r1_vision import top_motion as tm
from r1_vision.optics_undistort import IDENTITY, Optics


class Reference:
    def __init__(self):
        original = (
            Path(__file__).resolve().parents[1] / "integration/RK3588-V3.1/top_motion_kernel.c"
        )
        self.identity = sha256(original.read_bytes()).hexdigest()
        assert self.identity == "79764e556e4e389b36d1e260a5402db668cb2c14d6acaadf0e0028a8c4d9bcf4"
        self.before = C.CDLL(os.environ["RK_NARROW31_LIB"]).r1_narrow
        self.before.argtypes = tm._narrow.argtypes
        self.before.restype = C.c_int
        self.calls = 0

    @staticmethod
    def args(model, image):
        h, w = image.shape[:2]
        return image.ctypes.data, w, h, image.strides[0], tm._NPTR, model.model, model.state

    def compare(self, model, image):
        args = self.args(model, image)
        old = (C.c_double * 3)()
        new = (C.c_double * 3)()
        n = self.before(*args, old)
        m = tm._narrow(*args, new)
        assert n == m and bytes(old) == bytes(new)
        self.calls += 1
        return n, bytes(old)

    def edges(self, folder):
        # Put the projected 12 px strip on both sides of each rejection
        # boundary. Change pitch, row alignment, crop origin and Brown model.
        h, w = 106, 115
        v, u = np.indices((h, w))
        rows = []
        rng = np.random.default_rng(882133)
        ds = (-0.75, -0.05, 0.0, 0.005, 0.25, 0.9, 1.1, 2.0)
        camera = None
        for side, j, pad, curved, radius in product(
            range(4), range(8), (0, 1, 7, 67), (0, 1), (18, 23, 30, 37)
        ):
            i = len(rows)
            x, y = 57.125, 53.75
            a = radius + 6 + ds[j]
            if side == 0:
                x = 2 + a
            elif side == 1:
                x = w - 3 - a
            elif side == 2:
                y = 2 + a
            else:
                y = h - 3 - a
            left, top = (32, 16) if i % 3 else (0, 0)
            center = complex(x + left, y + top)
            lens = IDENTITY
            if curved:
                lens = Optics(
                    [[440, 0, 74.75], [0, 424, 56.5], [0, 0, 1]],
                    [-0.08, 0.07, 0.0007, -0.0015, 0.003],
                    size=(1280, 720),
                )
            model = tm.TopMotion(lens, center, center, radius, 1 + 0j, 60, 203.62)
            model.state[6], model.state[7] = left, top
            if curved:
                if camera is None:
                    camera = list(model.model)
                assert camera == list(model.model)
            stride = 3 * w + pad
            start = i % 16
            data = np.full(start + h * stride, 123, dtype=np.uint8)
            grid = data[start:].reshape(h, stride)
            image = grid[:, : 3 * w].reshape(h, w, 3)
            image[:] = (211, 222, 201)
            image[np.hypot(u - x, v - y) <= radius] = (25, 35, 136)
            image += rng.integers(0, 6, (h, w, 3), dtype=np.uint8)
            n, out = self.compare(model, image)
            grid[:, 3 * w :] = 17
            data[:start] = 241
            assert self.compare(model, image) == (n, out)
            rows.append(
                (
                    side,
                    j,
                    pad,
                    curved,
                    radius,
                    start,
                    left,
                    top,
                    n,
                    sha256(out).hexdigest(),
                    *struct.unpack("<3d", out),
                    sha256(image.tobytes()).hexdigest(),
                    sha256(
                        bytes(model.state) + (bytes(model.model) if model.model else b"")
                    ).hexdigest(),
                    sha256(tm._NORMALS.tobytes()).hexdigest(),
                )
            )
        with (folder / "strips.csv").open("w", encoding="ascii", newline="") as fp:
            wr = csv.writer(fp)
            wr.writerow(
                (
                    "side",
                    "offset",
                    "padding",
                    "brown",
                    "radius",
                    "alignment",
                    "left",
                    "top",
                    "support",
                    "output_sha256",
                    "dx",
                    "dy",
                    "dr",
                    "pixels_sha256",
                    "camera_sha256",
                    "directions_sha256",
                )
            )
            wr.writerows(rows)
        basis = dict(directions=tm._NORMALS.ravel().tolist(), camera=camera)
        (folder / "strip-inputs.json").write_text(
            json.dumps(basis, allow_nan=False) + "\n", encoding="ascii"
        )
        yes = sum(x[8] > 0 for x in rows)
        assert 0 < yes < len(rows)
        return dict(cases=len(rows), visible=yes, clipped=len(rows) - yes)

    def compare_cost(self, folder):
        # Development comparison, not a replacement for the strict single
        # call timer. Use exactly the same state and rotate the AB order.
        from onset_replay import IDS, fixture, camera, decode

        rows = []
        for color in IDS:
            f = fixture(37, color, 1, 40.0)
            frame = decode(f.jpeg(0, 58.0), np.empty((720, 1280, 3), np.uint8))
            c = camera(f, 40.0)
            lens = Optics(
                [[710, 0, f.u], [0, 710, f.v], [0, 0, 1]], [-0.02, 0.02, 0, 0, 0], size=(1280, 720)
            )
            model = tm.TopMotion(
                lens, complex(f.u, f.v), complex(*c.p), c.radius, 1 + 0j, 60, 203.62
            )
            assert self.compare(model, frame)[0]
            args = (*self.args(model, frame), (C.c_double * 3)())
            for j in range(34):
                pair = [0, 0]
                for k in (j % 2, 1 - j % 2):
                    fn = (self.before, tm._narrow)[k]
                    start = time.perf_counter_ns()
                    for _ in range(32):
                        fn(*args)
                    pair[k] = time.perf_counter_ns() - start
                if j >= 2:
                    rows.append((color, j - 2, 32, *pair))
        with (folder / "paired-cost.csv").open("w", encoding="ascii", newline="") as fp:
            wr = csv.writer(fp)
            wr.writerow(("color", "index", "calls", "v31_ns", "v32_ns"))
            wr.writerows(rows)
        return dict(
            pairs=len(rows),
            calls=32 * len(rows),
            old_us=float(np.median([r[3] for r in rows])) / 32000,
            new_us=float(np.median([r[4] for r in rows])) / 32000,
        )
