"""QR camera freshness, independent of the locked task shown on the old UI."""
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_vision.station_qr import StationQR, FrameVotes
from r1_vision.vision_mode import compute_mode_flags

CODE = "156+123+516+231"
OTHER = "156+213+516+132"


def image(ns, payload):
    sec, nsec = divmod(int(ns), 10**9)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=nsec)), data=payload)


def picture(text=CODE):
    if hasattr(cv2, "QRCodeEncoder_create"):
        bitmap = cv2.QRCodeEncoder_create().encode(text)
    else:
        import qrcode
        bitmap = np.asarray(qrcode.make(text).convert("L"))
    bw = cv2.copyMakeBorder(bitmap, 6, 6, 6, 6, cv2.BORDER_CONSTANT, value=255)
    bw = cv2.resize(bw, (420, 420), interpolation=cv2.INTER_NEAREST)
    return cv2.imencode(".jpg", bw, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def test_real_jpeg_decode_three_identical_exposures_and_switch():
    start = t = 1_000_000_000
    qr = FrameVotes(lambda: t)
    a, b = picture(CODE), picture(OTHER)
    assert qr.process(image(start, a), NS()) is None
    for j, data in enumerate((a,a,a,b,b,b)):
        t += 70_000_000
        frame = image(t, data)
        msg = qr.process(frame, NS())
        assert msg.header is frame.header
        assert msg.confirmed == (j in (2,5)) and not msg.latched
        assert msg.text == (CODE if j < 3 else OTHER)
        assert msg.group1 == [1,5,6] and msg.group3 == [5,1,6]
        assert msg.scans == j+1 == msg.hits and msg.age_s == 0.
        assert qr.process(frame, NS()) is None  # replay
    assert qr.process(image(t-10_000_000,b), NS()) is None
    assert qr.process(image(t+1,b), NS()) is None
    assert qr.process(image(t+1_000_000,b), NS()) is None
    t += 900_000_000
    assert qr.process(image(t-601_000_000,b), NS()) is None
    assert not qr.process(image(t,b), NS()).confirmed


def test_invalid_code_or_damaged_buffer_resets_streak():
    t = 0
    items = iter((CODE, CODE, "", CODE, CODE, "156+555+516+231", CODE, CODE, CODE, CODE, CODE))
    qr = FrameVotes(lambda: t, lambda x:(next(items), "stub"))
    data = picture()
    for i in range(12):
        t += 70_000_000
        msg = qr.process(image(t, b"" if i == 8 else data), NS())
        if i == 8:
            assert msg is None
        else:
            assert msg.confirmed == (i == 11)
            if i in (2,5):
                assert msg.text == "" and msg.age_s == -1.


def test_qr_camera_lifetime_and_restart():
    assert not any(compute_mode_flags("station_qr")[k] for k in
                   ("rings", "materials", "turntable", "pickup", "stacked"))
    sent, subs = [], []
    t = 0
    def subscribe(kind, topic, cb, qos):
        assert topic == "/r1/camera/qr/image/compressed"
        subs.append(cb)
        return cb
    node = NS(create_subscription=subscribe, destroy_subscription=subs.remove,
              get_clock=lambda:NS(now=lambda:NS(nanoseconds=t)))
    owner = StationQR(node, None, object, NS, NS(publish=sent.append))
    data = picture()
    owner.activate(True)
    for _ in range(2):
        t += 70_000_000
        subs[0](image(t,data))
    owner.activate(True)
    assert len(subs) == 1
    t += 70_000_000
    subs[0](image(t,data))
    assert not any(m.confirmed for m in sent)
    assert [m.scans for m in sent] == [1,2,1]
    owner.activate(False)
    assert not subs and owner.reader is None
    owner.receive(image(t+1,data))
    assert len(sent) == 3
