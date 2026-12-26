"""Static-only recovery of a clipped view, without writing a vision profile.

The frozen detector can publish a middle-only ground cue only when an old
reference exists. On three fresh misses, feed a temporary map prediction to
the same detector in memory. On stack candidate conflicts, require a fresh
unique top triple without the old stack/reference scale gate. No change of
vision mode, no motion or TF writes, and no subscription on the fast path.
"""
from __future__ import annotations

import math

from .camera_ops_extrinsic import map_pixels, principal_point
from .look_and_move import CaptureError, LookAndMoveAligner


def _top_middle(frame, session):
    """Only a unique adjacent pair with the missing third cut by an image edge.

    Returns a ground-equivalent middle cue for one straight recovery only.
    It may never enter absolute registration or the arm solver.
    """
    from r1_vision.stacked_tops import _face_sets
    ext = session._direct
    center = principal_point(ext, session.arm.poses.hand_eye_scan)
    nominal = ext.body(map_pixels(ext, session.stage, session.nominal)[1])
    distinct = []
    for faces in _face_sets(frame, {}):
        for u, v, d in faces:
            if all(math.hypot(u-a,v-b) > .27*r for a,b,r in distinct):
                distinct.append((u,v,d))
        if len(distinct) > 2:
            return None
    if len(distinct) != 2:
        return None
    (a,b,d), (x,y,k) = distinct
    pitch = math.hypot(a-x,b-y)
    if not (.75 <= pitch/(150.*ext.ppm) <= 1.85 and .135*pitch <= min(d,k)
            and max(d,k) <= min(.43*pitch, 1.28*min(d,k))):
        return None
    height, width = frame.shape[:2]
    matches = []
    for mid, other in (distinct, distinct[::-1]):
        m, o = complex(*mid[:2]), complex(*other[:2])
        missing = 2*m-o
        if min(missing.real, width-missing.real, missing.imag, height-missing.imag) > max(d,k)/2:
            continue
        def ground(z):
            v = center+(z-center)*ext.ppm*150./pitch
            return v.real, v.imag
        q = ext.body(ground(m))
        edge = ext.body(ground(o))
        if math.dist(q, nominal) < 69. and abs(edge[1]-q[1]) <= 150.*math.sin(math.radians(12.)):
            matches.append(ground(m))
    return matches[0] if len(matches)==1 else None


class RecoveryCamera:
    def __init__(self, session):
        from r1_vision.ring_detect import RingCfg, RingStationDetector
        self.session = session
        self.latest = None
        self.used = session.align.last_stamp
        self.stack = session.layer == "stacking"
        if self.stack:
            from r1_vision.stacked_detect import make_detector
            self.detector = make_detector(ring_config=RingCfg())
        else:
            ext = session._direct
            reference = tuple(sorted(map_pixels(ext, session.stage, session.nominal)))
            affine = tuple(tuple(x/ext.ppm for x in row) for row in ext.rot_2x2)
            self.detector = RingStationDetector(RingCfg(reference_centers_px=reference,
                                                        image_to_station_affine=affine))

    def decode(self, frame):
        result = self.detector.detect(frame)
        partial = False
        if self.stack:
            pts = result.centers_px
            if not result.detected:
                cue = _top_middle(frame, self.session)
                partial, pts = cue is not None, (cue,) if cue else ()
        else:
            partial = result.scope == "partial"
            pts = tuple((p.center_x,p.center_y) for p in result.rings)
        return dict(layer=self.session.layer, partial=partial, centres=pts, detail=result.detail,
                    detected=bool(result.detected), stable=bool(result.stable))

    def read(self, layer):
        import cv2
        import numpy as np
        item = self.latest
        if item is None or item[0]["stamp_ns"] <= self.used:
            return {}
        stamp, data = item
        self.used = stamp["stamp_ns"]
        if not 0 <= self.session.motion.now()-stamp["captured"] < .6:
            return {}
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise CaptureError("复核帧无法解码")
        result = self.decode(frame)
        if self.session.motion.now()-stamp["captured"] >= .6:
            raise CaptureError("复核图像过期，停止工位动作")
        return dict(result, **stamp)


def recover_view(node, session):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from .station_runtime import frame_time
    camera = RecoveryCamera(session)

    def receive(msg):
        camera.latest = frame_time(node, msg), msg.data

    sub = node.create_subscription(CompressedImage, "/r1/camera/main/image/compressed", receive,
                                   qos_profile_sensor_data, callback_group=node.callback_group)
    try:
        reader = LookAndMoveAligner(session.motion, camera.read, event=session.event)
        reader.last_stamp = session.align.last_stamp
        frame = reader.capture(session.layer, count=3, allow_partial=True)
        session.motion.wait()
        session.align.last_stamp = reader.last_stamp
        return frame
    finally:
        node.destroy_subscription(sub)
