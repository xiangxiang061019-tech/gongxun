"""Differential tests of partial JPEG decoding with a tilted, distorted camera.
Vary the position of the principal ray independently of the sensor renderer.
Compare the native estimates, not the server's display or a saved crop.
"""

from pathlib import Path
from itertools import product
import argparse
import csv
import json
import os
import sys

import cv2
import numpy as np


def run(folder):
    from indexed_sensor import fixture, vertical, IDS
    from onset_replay import camera, decode, decoder
    from r1_vision.top_motion import TopMotion
    from r1_vision.optics_undistort import Optics
    from r1_vision.wrist_frames import WindowFrames

    from strip_checks import Reference

    cv2.setNumThreads(1)
    parity = Reference()
    if not decoder().handle:
        raise RuntimeError("需要 TurboJPEG 整帧基准")
    full = np.empty((720, 1280, 3), np.uint8)
    frame = np.full_like(full, 237)
    poses = [
        (-0.26, 0.47),
        (0.165, 0.46),
        (-0.26, -0.47),
        (0.165, -0.46),
        (0.0, 0.0),
        (0.32, 0.46),
        (0.32, -0.46),
    ]
    rows = []
    for number, (rx, ry) in enumerate(poses):
        a = cv2.Rodrigues(np.array((rx, ry, 0.0)))[0]
        source = fixture(37, 1, 1, 40.0)
        coeff = [
            -0.09,
            0.007,
            0.001,
            -0.0015,
            0.003,
            0.002,
            -0.001,
            0.002,
            0.0003,
            0.0001,
            -0.0002,
            0.00002,
        ]
        d = coeff[: [4, 5, 8, 12, 5, 5, 12][number]]
        lens = Optics(
            [[source.f, 0, source.u], [0, source.f * 0.994, source.v], [0, 0, 1]],
            d,
            size=(1280, 720),
            R=a,
        )
        base = camera(source, 40.0)
        p = complex(*base.p)
        principal = complex(source.u, source.v)
        target = lens.raw(p)
        left = int(np.clip(round(target.real) - 188, 0, 1280 - 376))
        top = int(np.clip(round(target.imag) - 188, 0, 720 - 376))
        yy, xx = np.mgrid[top : top + 376, left : left + 376].astype(np.float32)
        points = np.stack((xx, yy), axis=-1)
        # Generate what this physical sensor sees by inverse lookup. This is
        # independent of the C kernel's local quadratic Taylor approximation.
        maps = cv2.undistortPoints(
            points.reshape(-1, 1, 2), lens.K, lens.dist, R=a, P=lens.P
        ).reshape(points.shape)
        frame.fill(237)
        for cid, z, sign in product(IDS, (40.0, 89.98), (-1, 1)):
            scene = fixture(37, cid, sign, z)
            scene.start = 3.5 / 60
            scene.orbit = 100.0
            _, at = vertical(z)
            ref, wrist = [
                TopMotion(lens, principal, p, base.radius, 1 + 0j, 60, 203.62) for _ in range(2)
            ]
            stream = WindowFrames(wrist, wrist.window())
            for j in range(-3, 5):
                t = j / 60.0
                scene.jpeg(t, at(max(t, 0)), descent=at)
                frame[top : top + 376, left : left + 376] = cv2.remap(
                    scene.frame, maps, None, cv2.INTER_LINEAR, borderValue=(237, 237, 237)
                )
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 94])
                assert ok
                bgr = decode(jpeg, full)
                stream.offer(
                    (jpeg.tobytes(), round(1e9 * (t + 1)), round(1e9 * (t + 1.004)), "soe")
                )
                with stream.latest(j + 3, 0) as v:
                    x, y = v.origin
                    h, w = v.bgr.shape[:2]
                    error = cv2.norm(v.bgr, bgr[y : y + h, x : x + w], cv2.NORM_INF)
                    parity.compare(ref, bgr)
                    parity.compare(wrist, v.bgr)
                    pair = ref.sample(bgr)
                    q = wrist.sample(v.bgr)
                    if number >= 5:
                        assert error == 0 and pair is None and q is None
                        rows.append(
                            (number, len(d), cid, z, sign, j, x, y, error, 0, 0, "", "", "")
                        )
                        continue
                    assert (
                        error == 0
                        and pair is not None
                        and q == pair
                        and ref.support == wrist.support
                    ), (number, cid, z, sign, j, error, pair, q)
                    a0, b0 = ref.chord(bgr), wrist.chord(v.bgr)
                    assert a0 == b0 and ref.chords == wrist.chords
                    rows.append(
                        (
                            number,
                            len(d),
                            cid,
                            z,
                            sign,
                            j,
                            x,
                            y,
                            error,
                            ref.support,
                            ref.chords,
                            *q,
                            b0,
                        )
                    )
            stream.close()
    visible = [q for q in rows if q[0] < 5]
    assert len(rows) == 1344 and len(visible) == 960 and all(q[10] >= 27 for q in visible)
    with (folder / "brown.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            (
                "pose",
                "coefficients",
                "color",
                "z",
                "sign",
                "frame",
                "left",
                "top",
                "max_channel_error",
                "radii",
                "chords",
                "tangent_px",
                "distance_px",
                "bottom_px",
            )
        )
        w.writerows(rows)
    return dict(
        poses_rad=poses,
        frames=len(rows),
        max_channel_error=max(q[8] for q in rows),
        visible=len(visible),
        clipped=len(rows) - len(visible),
        min_radii=min(q[9] for q in visible),
        min_chords=min(q[10] for q in visible),
        different_estimates=0,
        v31_kernel_sha256=parity.identity,
        edges=parity.edges(folder),
        cost=parity.compare_cost(folder),
        bit_equal_calls=parity.calls,
    )


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
    from native import ROOT, SRC, compile_to
    from qualify import source_hash

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--jpeg-sdk", type=Path)
    cli.add_argument("--turbojpeg", type=Path)
    opts = cli.parse_args()
    work = opts.output.resolve()
    if not __debug__ or work.exists() or work.is_relative_to(ROOT):
        cli.error("开启断言并指定发布树外的新目录")
    if opts.jpeg_sdk:
        os.environ["R1_TEST_JPEG_SDK"] = str(opts.jpeg_sdk.resolve(strict=True))
    if opts.turbojpeg:
        os.environ["R1_TEST_TURBOJPEG"] = str(opts.turbojpeg.resolve(strict=True))
    sys.path[:0] = [str(SRC / k) for k in ("r1_vision", "r1_base")]
    work.mkdir(parents=True)
    compile_to(work / "lib", ("rig", "vision", "narrow31"))
    result = dict(run(work), source_sha256=source_hash(), opencv=cv2.__version__, hardware=False)
    (work / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print(result)


if __name__ == "__main__":
    main()
