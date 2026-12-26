"""Tests for Layer 57 persistent arm_auto_home (R1_QUIET_BOOT=0) and quiet-boot fallback."""
import json
from types import SimpleNamespace as NS

from r1_ui import bridge_node as ui
from r1_ui.arm_auto_home import ArmAutoHomer


def _make_bridge(tmp_path, monkeypatch, quiet_boot: str, enabled_saved: bool):
    cal_file = tmp_path / "arm_calibration.json"
    cal_file.write_text(
        json.dumps({"arm_auto_home": {"enabled": enabled_saved, "settle_s": 0.5}}),
        encoding="utf-8",
    )
    monkeypatch.setattr(ui, "ARM_CAL_FILE", cal_file)
    monkeypatch.setenv("R1_QUIET_BOOT", quiet_boot)
    n = object.__new__(ui.BridgeNode)
    n.arm_auto_home = ArmAutoHomer()
    n._saved_gripper_cal = {"closed_raw": None, "center_raw": None, "open_raw": None, "speed": 400}
    n._saved_arm_cal = {k: dict(v) for k, v in ui.DEFAULT_ARM_SMOOTH.items()}
    n._legacy_target_uv = None
    n._legacy_kinematics = {}
    n._boot_autohome_inhibit = ui.os.environ.get("R1_QUIET_BOOT") == "1"
    n._log = lambda msg: None
    n._load_arm_calibration()
    return n, cal_file


def test_quiet_boot_0_honors_saved_autohome_enabled_true(tmp_path, monkeypatch):
    n, _ = _make_bridge(tmp_path, monkeypatch, "0", True)
    assert n._boot_autohome_inhibit is False
    st = n._home_status()
    assert st["enabled"] is True
    assert "保持静止" not in st["reason"]


def test_quiet_boot_0_honors_saved_autohome_enabled_false(tmp_path, monkeypatch):
    n, _ = _make_bridge(tmp_path, monkeypatch, "0", False)
    assert n._boot_autohome_inhibit is False
    st = n._home_status()
    assert st["enabled"] is False


def test_quiet_boot_1_still_inhibits_for_backwards_compat(tmp_path, monkeypatch):
    n, _ = _make_bridge(tmp_path, monkeypatch, "1", True)
    assert n._boot_autohome_inhibit is True
    st = n._home_status()
    assert st["enabled"] is False
    assert "保持静止" in st["reason"]
