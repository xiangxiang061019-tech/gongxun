"""Physical endpoints for the existing schema 514, including F429 FD rounding."""

from struct import Struct
from .settings import FACTORY, centi, checked

_FLOAT = Struct("<f")


def _f32(value):
    return _FLOAT.unpack(_FLOAT.pack(value))[0]


def _nominal(c, pitch):
    # arm_mm_to_tenths(command/100.f) uses single precision at each step.
    ticks = _f32(_f32(_f32(abs(c) / 100) * 3600) / (pitch // 100))
    return (-1 if c < 0 else 1) * int(_f32(ticks + 0.5))


def trims(cfg, k, goal):
    """Return neutral, positive and negative trims, in hundredths.

    The MCU knows X.max, but not custom X.min or R.min/max. Direction is
    witnessed on the board and can survive an idle period. Validate all
    flanks before sending any part of a move, including an approach point.
    """
    limits = cfg.limits[k]
    lo, hi = (centi(limits[n]) for n in ("min_limit", "max_limit"))
    if not lo <= goal <= hi:
        raise ValueError(f"{k.upper()} 目标超出软限位")
    if k == "z":
        return 0, 0, 0
    if k == "x":
        pitch, amount = 4000, centi(cfg.x_backlash_mm)
        low, high = 0, min(hi, 500) if goal <= 500 else hi
    else:
        pitch, amount = 12000, centi(cfg.r_backlash_deg)
        low, high = map(centi, FACTORY["r"])
    nominal = _nominal(goal, pitch)

    def physical(sign):
        trim = max(low, min(high, goal + sign * amount)) - goal
        while True:
            extra = (abs(trim) * 3600 + pitch // 2) // pitch
            count = nominal + (extra if trim >= 0 else -extra)
            if not trim or low * 3600 <= count * pitch <= high * 3600:
                break
            trim -= sign
        if not (lo <= goal + trim <= hi and lo * 3600 <= count * pitch <= hi * 3600):
            raise ValueError(f"{k.upper()} 回差补偿或编码器取整后超出软限位，请将目标向内调整")
        return trim

    return tuple(physical(s) for s in (0, 1, -1))


def check_target(cfg, k, value):
    goal = centi(checked(k, value, cfg.limits))
    trims(cfg, k, goal)
    return goal


def near_endpoint(cfg, k, value, measured, tolerance):
    try:
        goal = centi(value)
        offsets = trims(cfg, k, goal)
    except ValueError:
        return False
    return any(abs(measured - goal - v) <= tolerance for v in offsets)


def angular_gap(a, b):
    return abs((a - b + 18000) % 36000 - 18000)

