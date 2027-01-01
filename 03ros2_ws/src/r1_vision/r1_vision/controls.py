"""V4L2 integer controls, one verified profile per camera and mode.

Linux UAPI include/uapi/linux/{videodev2,v4l2-controls}.h. A successful
S_CTRL is never sufficient: inactive controls may silently keep old values.
"""

from __future__ import annotations
import struct
from fractions import Fraction

USER = 0x00980900
CAMERA = 0x009A0900
CID = dict(
    contrast=USER + 1,
    brightness=USER,
    saturation=USER + 2,
    backlight_compensation=USER + 28,
    power_line_frequency=USER + 24,
    gamma=USER + 16,
    sharpness=USER + 27,
    auto_exposure=CAMERA + 1,
    white_balance_automatic=USER + 12,
    autogain=USER + 18,
    exposure_time_absolute=CAMERA + 2,
    white_balance_temperature=USER + 26,
    gain=USER + 19,
)
AE = ("auto_exposure", "exposure_time_absolute", "gain")
WB = ("white_balance_automatic", "white_balance_temperature")


def profile(exposure, temperature, gain, *, qr=False, gamma=None, sharpness=None, saturation=48):
    # Disable auto loops before dependent controls, including optional AGC.
    if not 1 <= exposure <= 10000 or not 1000 <= temperature <= 15000 or not 0 <= gain <= 65535:
        raise ValueError("invalid manual camera controls")
    return dict(
        contrast=0,
        brightness=0,
        backlight_compensation=0,
        power_line_frequency=1,
        saturation=saturation,
        gamma=(100 if qr else 130) if gamma is None else gamma,
        sharpness=(2 if qr else 5) if sharpness is None else sharpness,
        auto_exposure=1,
        white_balance_automatic=0,
        autogain=0,
        exposure_time_absolute=exposure,
        white_balance_temperature=temperature,
        gain=gain,
    )


def apply(call, target, *, write):
    values, failed = {}, []
    if write:
        for key, value in target.items():
            try:
                call(28, bytearray(struct.pack("<Ii", CID[key], value)))
            except OSError:
                failed.append(key)
    for key in (*AE, *WB, "autogain"):
        try:
            data = call(27, bytearray(struct.pack("<Ii", CID[key], 0)))
            values[key] = struct.unpack_from("<i", data, 4)[0]
        except OSError:
            values[key] = None

    def confirmed(keys):
        return all(values[k] == target[k] for k in keys)

    return dict(
        exposure_locked=confirmed(AE) and values["autogain"] in (None, 0),
        wb_locked=confirmed(WB),
        controls=values,
        requested={k: target[k] for k in (*AE, *WB)},
        write_errors=failed,
    )


def supports_mjpeg(call, width, height, fps):
    """Enumerate discrete, continuous and stepwise intervals of this format."""
    target = Fraction(1, fps)
    for index in range(64):
        buf = bytearray(52)
        struct.pack_into("<I4sII", buf, 0, index, b"MJPG", width, height)
        try:
            call(75, buf)
        except OSError:
            return False
        kind, a, b, c, d, e, f = struct.unpack_from("<7I", buf, 16)
        if not a or not b:
            return False
        if kind == 1:
            if abs(float(Fraction(a, b) / target) - 1.0) < 0.003:
                return True
        elif kind in (2, 3) and c and d:
            lo, hi = Fraction(a, b), Fraction(c, d)
            return lo <= target <= hi and (
                kind == 2 or bool(e and f and ((target - lo) / Fraction(e, f)).denominator == 1)
            )
        else:
            return False
    return False
