from pathlib import Path
import json
import re
from types import SimpleNamespace

import pytest
from r1_ui import bridge_node as ui
from test_servo_tray import rig


def test_motor_label():
    assert ui.ARM_FAULT_NAMES[2] == "MOTOR"
    js = (Path(__file__).parents[1]/"r1_ui/static/app.js").read_text("utf8")
    table = re.search(r"const FAULTS = \{([^}]*)\}", js)[1]
    assert json.loads(re.search(r'MOTOR:\s*("[^"]+")', table)[1]) == "电机/总线异常"


@pytest.mark.parametrize("rx, expected", [(42.01, 100.), (41.40, None), (43., None)])
def test_snapshot_rotate_min_z(rig, monkeypatch, rx, expected):
    n = rig.n
    n.odom = n.task_message = n.mission_status = None
    n.selected_zone = 1
    n.route_id = n.vision_mode = ""
    n.turntable_state = n.rings_state = n.pickup_state = None
    n.turntable_received_at = n.rings_received_at = n.pickup_received_at = None
    n.materials_received_at = None
    n.board_state, n.task_progress, n.events, n.materials = {}, {}, [], []
    n.mission_startup_scan_enabled = n.mission_wait_for_task_code = n.base_pose_valid = False
    n._execution_blocker = lambda now: ""
    n._plan_summary = n._home_status = lambda: {}
    rig.axes["2"].update(rx_mono=rx, rotate_min_z_mm=100.)
    # A frame can arrive after snapshot entry while it is acquiring the lock.
    times = iter([42., 42.02])
    monkeypatch.setattr(ui, "time", SimpleNamespace(monotonic=lambda: next(times, 42.02),
                                                    time=lambda: 1780000000.))
    assert n.snapshot()["debug"]["rotate_min_z_feedback"] == expected

