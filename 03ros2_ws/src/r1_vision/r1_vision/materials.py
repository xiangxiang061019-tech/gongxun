"""Material measurements use the native top plane and a single color source."""

from dataclasses import dataclass
import cv2

from .color_lab import classifier
from .frustum import measured_tops, black_cap, TopCircle
from .optics_undistort import current


@dataclass(frozen=True)
class Material:
    color_id: int
    center_x: float
    center_y: float
    area: float
    top_circle: TopCircle


def measure_materials(frame, *, plane, optics=None, rim=None, top_only=True):
    if not top_only or plane is None:
        raise ValueError("需要已标定的物料顶面")
    h, w = frame.shape[:2]
    wide = min(960, w)
    scale = wide / w
    small = (
        cv2.resize(frame, (wide, round(h * scale)), interpolation=cv2.INTER_AREA) if scale < 1 else frame
    )
    lens = optics or current()
    labels = classifier().labels(small)
    rows = measured_tops(frame, labels, lens, scale, plane, rim=rim, small=small)
    out = []
    for cid, cap, area in rows:
        if cid == 5:
            robust = black_cap(frame, lens, plane, cap)
            if robust is not None:
                cap = robust
        out.append(Material(cid, *cap.feature, area, cap))
    return out
