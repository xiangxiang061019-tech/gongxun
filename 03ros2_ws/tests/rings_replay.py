"""Independent PDF-target render, cold acquire, compressed track and missing slots."""

from pathlib import Path
import csv
import cv2
import numpy as np

from cad_camera import scene, variations
from r1_vision.ring_detect import RingCfg, RingStationDetector


def draw(frame, hit, path):
    out = frame.copy()
    for ix, (x, y) in enumerate(hit, 1):
        pt = (int(round(x)), int(round(y)))
        cv2.drawMarker(out, pt, (35, 42, 225), cv2.MARKER_CROSS, 36, 2, cv2.LINE_AA)
        cv2.putText(
            out,
            str(ix),
            (pt[0] - 15, pt[1] - 37),
            cv2.FONT_HERSHEY_DUPLEX,
            1.0,
            (26, 62, 236),
            2,
            cv2.LINE_AA,
        )
    path.write_bytes(cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes())


def jpeg(bgr, quality):
    data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])[1]
    return cv2.imdecode(data, 1)


def run(folder):
    folder = Path(folder)
    rows = []
    for i, params in enumerate(variations()):
        case = scene(**params)
        bgr, lens, truth = case.bgr, case.lens, case.native
        for mask, missing in ((0.86, 0), (0.0, 0), (0.86, 1), (0.86, 2), (0.86, 3)):
            cfg = RingCfg(
                direct=True,
                body_reference_uv=(1.0, 0.0),
                predicted_span_px=case.ppm * 300 if mask else 0.0,
                mask_bottom_ratio=mask,
            )
            det = RingStationDetector(cfg, optics=lens)
            image = bgr.copy()
            if missing in (1, 3):
                # Acquire the anchor from a real clear observation, never from
                # the renderer's truth. A 150 mm pair alone has no slot ID.
                anchor = det.detect(bgr)
                assert anchor.detected and len(anchor.rings) == 3
            if missing:
                pt = tuple(np.rint(truth[missing - 1]).astype(int))
                cv2.circle(image, pt, int(55 * case.ppm), (20, 32, 89), -1)
            for j, quality in enumerate((0, 93) if missing else (0, 96, 89)):
                view = jpeg(image, quality) if quality else image
                hit = det.detect(view)
                assert hit.detected and hit.missing_ring == missing, (i, missing, j, hit.detail)
                assert len(hit.rings) == (2 if missing else 3)
                centers = np.asarray(hit.solved_centers_px)
                assert centers.shape == (3, 2)
                err = np.linalg.norm(centers - truth, axis=1)
                rows.append((i, mask, missing, j, *err, hit.process_ms))
                if i == 0 and j == 0 and mask and missing in (0, 3):
                    draw(view, centers, folder / ("rings_missing.jpg" if missing else "rings.jpg"))
    with (folder / "rings.csv").open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(("case", "mask", "missing", "frame", "left_px", "mid_px", "right_px", "ms"))
        out.writerows(rows)
    results = {}
    a = np.array(rows)
    assert len(a) == 48 * (6 + 6)
    for name, mask in [("full", a[:, 2] == 0), ("two", a[:, 2] != 0)]:
        for j in range(3 if name == "full" else 2):
            x = a[mask & (a[:, 3] == j)]
            err = x[:, 4:7]
            p99 = float(np.percentile(err, 99))
            assert p99 <= 0.015, (name, j, p99)
            stat = dict(
                count=len(x),
                p99_px=p99,
                maximum_px=float(err.max()),
                host_ms_p99=float(np.percentile(x[:, 7], 99)),
            )
            if name == "two":
                missing = x[:, 2].astype(int) - 1
                predicted = err[np.arange(len(x)), missing]
                measured = err[np.arange(3) != missing[:, None]]
                stat.update(
                    predicted_p99_px=float(np.percentile(predicted, 99)),
                    measured_p99_px=float(np.percentile(measured, 99)),
                )
                assert max(stat["predicted_p99_px"], stat["measured_p99_px"]) <= 0.015, stat
            results[name + "_" + str(j)] = stat
    return results
