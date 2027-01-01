"""Assign identical second exposures to two top detectors and registrations.

The plant, seeds, video generator and remaining estimator inputs are V3.2 in
both arms of this comparison. Historical full-stack outputs are separate.
"""

from __future__ import annotations

import hashlib
import importlib.util
import sys
from unittest.mock import patch

from precision32 import ROOT, old_fitter
import stack_geometry as scene
import stack_replay
from vision_checks import save_csv


def fingerprint(rows):
    def record(index, frame, profile, lens, result, truth):
        assert len(rows) == index and frame.shape == (1080, 1920, 3)
        rows.append(hashlib.sha256(frame).hexdigest())

    return record


def reference(package, name, digest):
    path = ROOT / "integration/RK3588-V3.1" / (name + ".py")
    assert hashlib.sha256(path.read_bytes()).hexdigest() == digest
    spec = importlib.util.spec_from_file_location(package + ".v31_" + name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def compare(folder, circuit, pixels, rows):
    old_fitter()
    fitter = sys.modules["r1_vision.v31_frustum"]
    detector = reference(
        "r1_vision",
        "stacked_tops",
        "0cfe720b34b15bce66f27c726dc3c1c8922e67f2bdaabffabd4082f04beb090e",
    )
    extrinsic = reference(
        "r1_mission",
        "camera_ops_extrinsic",
        "b865e9c5a9e288af752e085ed2e1715f44f442c5769f2c8277800b81a0b757a8",
    )
    frozen = []
    with (
        patch.object(detector, "fit_frustum", fitter.fit_frustum),
        patch.object(detector, "measured_tops", fitter.measured_tops),
        patch.object(scene, "top_triplet", detector.top_triplet),
        patch.object(scene, "register", extrinsic.register),
        patch.object(scene, "solve_extrinsic", extrinsic.solve_extrinsic),
    ):
        previous, report = stack_replay.run(len(rows), course=circuit, capture=fingerprint(frozen))
    assert len(set(frozen)) == len(pixels) == len(rows) == len(previous)
    assert frozen == pixels
    for old, new in zip(previous, rows):
        for key in (
            "case stack_dz truth_mm estimated_mm white dx dy yaw ring_px ring1 ring2 ring3".split()
        ):
            assert old[key] == new[key], (key, old["case"], old[key], new[key])
    assert circuit.placed == 6 * len(rows) and circuit.returns == 2 * len(rows)
    save_csv(folder / "field-optics-v31.csv", previous)
    save_csv(
        folder / "field-pixels.csv",
        [
            dict(case=i, v31=before, v32=after)
            for i, (before, after) in enumerate(zip(frozen, pixels))
        ],
    )
    return dict(pairs=len(pixels), matched_pixels=True, legacy=report)
