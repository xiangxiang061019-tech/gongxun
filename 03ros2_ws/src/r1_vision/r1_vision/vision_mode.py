"""ROS-free vision operating-mode table matching cyqm_vision_gongxun-main."""

from __future__ import annotations

VISION_MODES = (
    "default",
    "idle",
    "station_qr",
    "turntable",
    "material_pickup",
    "turntable_pick",
    "ring_station",
    "ring_stacking",
    "all",
)

_MODE_ALIASES = {
    "": "default",
    "default": "default",
    "auto": "default",
    "idle": "idle",
    "station_qr": "station_qr",
    "0x01": "idle",
    "1": "idle",
    "turntable": "turntable",
    "disk": "turntable",
    "0x05": "turntable",
    "5": "turntable",
    "material_pickup": "material_pickup",
    "pickup": "material_pickup",
    "material": "material_pickup",
    "turntable_pick": "turntable_pick",
    "0x02": "material_pickup",
    "2": "material_pickup",
    "ring_station": "ring_station",
    "rings": "ring_station",
    "ring": "ring_station",
    "0x03": "ring_station",
    "3": "ring_station",
    "ring_stacking": "ring_stacking",
    "stacked": "ring_stacking",
    "stacking": "ring_stacking",
    "stack": "ring_stacking",
    "0x04": "ring_stacking",
    "4": "ring_stacking",
    "all": "all",
}


def normalize_vision_mode(mode: str) -> str:
    """Normalize a vision mode name or hex/code alias into VISION_MODES."""
    key = str(mode or "").strip().lower().replace("-", "_").replace(" ", "_")
    if key in _MODE_ALIASES:
        return _MODE_ALIASES[key]
    raise ValueError(f"unsupported vision mode: {mode!r}")


def compute_mode_flags(mode: str, default_flags: dict | None = None) -> dict:
    """Return detector enable flags & stride per operating mode.

    ``default_flags`` preserves launch-time backward compatibility when mode is ``"default"``.
    """
    norm = normalize_vision_mode(mode)
    base = dict(default_flags or {})
    if norm == "default":
        return {
            "mode": "default",
            "materials": bool(base.get("materials", True)),
            "rings": bool(base.get("rings", True)),
            "turntable": bool(base.get("turntable", False)),
            "pickup": bool(base.get("pickup", False)),
            "stacked": bool(base.get("stacked", False)),
            "turntable_every": max(1, int(base.get("turntable_every", 3))),
            "pickup_every": max(1, int(base.get("pickup_every", 3))),
            "stacked_every": max(1, int(base.get("stacked_every", 3))),
        }
    if norm in ("idle", "station_qr"):
        return {
            "mode": norm,
            "materials": False,
            "rings": False,
            "turntable": False,
            "pickup": False,
            "stacked": False,
            "turntable_every": 1,
            "pickup_every": 1,
            "stacked_every": 1,
        }
    if norm == "turntable":
        return {
            "mode": "turntable",
            "materials": False,
            "rings": False,
            "turntable": True,
            "pickup": False,
            "stacked": False,
            "turntable_every": 1,
            "pickup_every": 1,
            "stacked_every": 1,
        }
    if norm == "turntable_pick":
        return {
            "mode": norm, "materials": True, "rings": False,
            "turntable": False, "pickup": False, "stacked": False,
            "turntable_every": 1, "pickup_every": 1, "stacked_every": 1,
        }
    if norm == "material_pickup":
        return {
            "mode": "material_pickup",
            "materials": True,
            "rings": False,
            "turntable": False,
            "pickup": True,
            "stacked": False,
            "turntable_every": 1,
            "pickup_every": 1,
            "stacked_every": 1,
        }
    if norm == "ring_station":
        return {
            "mode": "ring_station",
            "materials": False,
            "rings": True,
            "turntable": False,
            "pickup": False,
            "stacked": False,
            "turntable_every": 1,
            "pickup_every": 1,
            "stacked_every": 1,
        }
    if norm == "ring_stacking":
        return {
            "mode": "ring_stacking",
            "materials": False,
            "rings": False,
            "turntable": False,
            "pickup": False,
            "stacked": True,
            "turntable_every": 1,
            "pickup_every": 1,
            "stacked_every": 1,
        }
    return {
        "mode": "all",
        "materials": True,
        "rings": True,
        "turntable": True,
        "pickup": True,
        "stacked": True,
        "turntable_every": 1,
        "pickup_every": 1,
        "stacked_every": 1,
    }
