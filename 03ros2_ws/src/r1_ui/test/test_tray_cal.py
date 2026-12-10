from pathlib import Path
import sys
import threading
import unittest

R1_UI_ROOT = Path(__file__).resolve().parents[1]
if str(R1_UI_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_UI_ROOT))

from r1_ui.tray_cal import TrayCalController  # noqa: E402


class TrayCalTest(unittest.TestCase):
    def _harness(self, *, rx_mono=10.0, pos=2048, online=True):
        state = {
            "now": 10.0,
            "cmds": [],
            "tt": {"servo_id": 2, "slot_positions": {"0": 682, "1": 2048, "2": 3413}},
            "g": {"online": online, "pos": pos, "torque_enabled": False, "rx_mono": rx_mono},
            "gc": {"current_raw": pos, "torque_enabled": False, "rx_mono": rx_mono},
        }

        def send_cmd(cmd):
            state["cmds"].append(dict(cmd))
            return {"ok": True}

        def save_tt(tt):
            state["tt"] = dict(tt)

        ctrl = TrayCalController(
            send_arm_cmd=send_cmd,
            read_servo_status=lambda: (dict(state["g"]), dict(state["gc"])),
            load_tray_config=lambda: dict(state["tt"]),
            save_tray_config=save_tt,
            gripper_id=1,
            sleep_fn=lambda s: state.__setitem__("now", state["now"] + float(s)),
            now_fn=lambda: state["now"],
        )
        return ctrl, state

    def test_enter_and_exit_command_sequences(self):
        ctrl, state = self._harness(rx_mono=9.0, pos=1900)
        st = ctrl.enter()
        self.assertTrue(st["active"])
        self.assertEqual(
            state["cmds"],
            [
                {"op": 10, "axis": 0, "target_cmm": 2, "speed": 0},
                {"op": 21, "axis": 0},
                {"op": 26, "axis": 0},
            ],
        )
        # Telemetry from before switch (rx_mono <= switched_at) must not be trusted.
        self.assertFalse(st["telemetry_fresh"])
        self.assertIsNone(st["pos"])

        # Advance telemetry timestamp after switch -> live ID=2 ticks appear.
        state["g"]["rx_mono"] = 10.25
        state["gc"]["rx_mono"] = 10.25
        st2 = ctrl.status()
        self.assertTrue(st2["telemetry_fresh"])
        self.assertEqual(st2["pos"], 1900)

        state["cmds"].clear()
        st_exit = ctrl.exit()
        self.assertFalse(st_exit["active"])
        self.assertEqual(
            state["cmds"],
            [
                {"op": 22, "axis": 0},
                {"op": 10, "axis": 0, "target_cmm": 1, "speed": 0},
            ],
        )

    def test_capture_guards_and_midpoint_without_op23(self):
        ctrl, state = self._harness(rx_mono=9.5, pos=600)
        # Must block capture when inactive.
        with self.assertRaises(RuntimeError):
            ctrl.capture(0)

        ctrl.enter()
        # Must block stale telemetry (rx_mono <= switched_at + 0.05).
        with self.assertRaises(RuntimeError):
            ctrl.capture(0)

        # Wrap-negative (>4095) must raise ValueError prompting 2048 midpoint.
        state["g"]["rx_mono"] = 10.30
        state["gc"]["rx_mono"] = 10.30
        state["g"]["pos"] = 65500
        state["gc"]["current_raw"] = 65500
        self.assertTrue(ctrl.status()["wrapped_negative"])
        with self.assertRaises(ValueError):
            ctrl.capture(0)

        # Midpoint emits op=21 then op=26 axis=2 and resets captured_mask.
        state["cmds"].clear()
        ctrl.set_midpoint()
        self.assertEqual(
            state["cmds"],
            [
                {"op": 21, "axis": 0},
                {"op": 26, "axis": 2},
            ],
        )
        self.assertEqual(state["tt"]["captured_mask"], 0)

        # Capture all 3 slots with fresh ID=2 telemetry -> saved locally without op=23!
        state["cmds"].clear()
        for slot, tick in ((0, 700), (1, 2048), (2, 3396)):
            state["g"]["rx_mono"] = 10.60
            state["gc"]["rx_mono"] = 10.60
            state["g"]["pos"] = tick
            state["gc"]["current_raw"] = tick
            res = ctrl.capture(slot)
            self.assertEqual(res["slot_positions"][str(slot)], tick)

        self.assertEqual(state["cmds"], [])  # Never emits op=23
        self.assertEqual(ctrl.status()["captured_mask"], 7)
        self.assertTrue(ctrl.status()["calibrated"])

        ctrl.clear()
        self.assertEqual(ctrl.status()["captured_mask"], 0)
        self.assertFalse(ctrl.status()["calibrated"])

    def test_status_never_blocks_on_enter_io_and_rollback_on_failure(self):
        entered_io = threading.Event()
        release_io = threading.Event()
        cmds = []

        def blocking_send(cmd):
            cmds.append(dict(cmd))
            if cmd["op"] == 10 and cmd["target_cmm"] == 2:
                entered_io.set()
                release_io.wait(timeout=2.0)
            elif cmd["op"] == 21:
                raise RuntimeError("simulated timeout")
            return {"ok": True}

        ctrl = TrayCalController(
            send_arm_cmd=blocking_send,
            read_servo_status=lambda: ({}, {}),
            load_tray_config=lambda: {"servo_id": 2},
            save_tray_config=lambda _tt: None,
            gripper_id=1,
            sleep_fn=lambda _s: None,
        )

        errs = []

        def run_enter():
            try:
                ctrl.enter()
            except Exception as exc:
                errs.append(exc)

        th = threading.Thread(target=run_enter, daemon=True)
        th.start()
        self.assertTrue(entered_io.wait(timeout=1.0))

        # Calling status() & is_active() concurrently while send_arm_cmd is blocked must succeed immediately.
        st = ctrl.status()
        self.assertFalse(st["active"])
        self.assertFalse(ctrl.is_active())

        release_io.set()
        th.join(timeout=2.0)
        self.assertEqual(len(errs), 1)
        # Verify op=10 ID=1 rollback ran automatically after op=21 raised!
        self.assertEqual(
            cmds,
            [
                {"op": 10, "axis": 0, "target_cmm": 2, "speed": 0},
                {"op": 21, "axis": 0},
                {"op": 10, "axis": 0, "target_cmm": 1, "speed": 0},
            ],
        )
        self.assertFalse(ctrl.is_active())

    def test_force_exit_restores_gripper_id_even_when_inactive(self):
        ctrl, state = self._harness()
        self.assertFalse(ctrl.is_active())
        st = ctrl.exit(force=True)
        self.assertFalse(st["active"])
        self.assertEqual(
            state["cmds"],
            [{"op": 10, "axis": 0, "target_cmm": 1, "speed": 0}],
        )

    def test_sync_from_config_loads_and_clamps_speed(self):
        ctrl, state = self._harness()
        self.assertEqual(ctrl.status()["speed"], 500)
        ctrl.sync_from_config({"servo_id": 2, "speed": 1250})
        self.assertEqual(ctrl.status()["speed"], 1250)
        ctrl.sync_from_config({"speed": 99999})
        self.assertEqual(ctrl.status()["speed"], 4095)
        ctrl.sync_from_config({"speed": -50})
        self.assertEqual(ctrl.status()["speed"], 0)

    def test_one_reference_generates_slots_and_direction_can_be_changed(self):
        ctrl, state = self._harness(pos=2048)
        ctrl.enter()
        state['now'] = 10.5
        state['g']['rx_mono'] = state['gc']['rx_mono'] = 10.5
        st = ctrl.capture_base()
        self.assertEqual(st['slot_positions'], {'0':2048,'1':2731,'2':3413})
        self.assertEqual(st['captured_mask'],7)
        st = ctrl.configure_indexing(60,-1)
        self.assertEqual(st['slot_positions'], {'0':2048,'1':1365,'2':683})
        self.assertEqual(state['tt']['calibration_mode'],'single_reference')
        with self.assertRaises(ValueError):ctrl.configure_indexing(60,0)
        self.assertEqual(state['tt']['direction'],-1)
        ctrl.clear()
        self.assertIsNone(ctrl.status()['base_tick'])


if __name__ == "__main__":
    unittest.main()
