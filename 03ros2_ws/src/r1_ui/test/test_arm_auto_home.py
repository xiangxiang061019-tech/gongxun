import sys
from pathlib import Path
import unittest

R1_UI_ROOT = Path(__file__).resolve().parents[1]
if str(R1_UI_ROOT) not in sys.path:
    sys.path.insert(0, str(R1_UI_ROOT))

from r1_ui.arm_auto_home import ArmAutoHomer  # noqa: E402


def make_arm(
    now,
    *,
    z_homed=False, x_homed=False, r_homed=False,
    z_state="READY", x_state="READY", r_state="READY",
    z_pos=0.0, x_pos=0.0, r_pos=0.0,
    z_max=144.7,
    fault=0,
):
    return {
        "0": {
            "state_name": z_state, "homed": z_homed, "pos": z_pos,
            "moving": z_state != "READY", "rx_mono": now,
            "max_limit": z_max, "motor_ok": True, "fault": fault,
        },
        "1": {
            "state_name": x_state, "homed": x_homed, "pos": x_pos,
            "moving": x_state != "READY", "rx_mono": now,
            "max_limit": 77.4, "motor_ok": True, "fault": fault,
        },
        "2": {
            "state_name": r_state, "homed": r_homed, "pos": r_pos,
            "moving": r_state != "READY", "rx_mono": now,
            "max_limit": 180.0, "motor_ok": True, "fault": fault,
        },
    }


class ArmAutoHomeTest(unittest.TestCase):
    def test_unhomed_boot_sequence_and_never_emits_op8(self):
        ah = ArmAutoHomer()
        ah.configure(enabled=True, settle_s=1.0, lift_after_home=True, lift_z_mm=150.0)
        emitted = []

        def run_step(arm, now):
            cmds = ah.step(arm, False, True, now, saved_z_max=160.0)
            for c in cmds:
                self.assertNotEqual(c["op"], 8)
            emitted.extend(cmds)
            return cmds

        # Boot settle wait
        c0 = run_step(make_arm(10.0), 10.0)
        self.assertEqual(c0, [])
        self.assertEqual(ah.state, "waiting_ready")
        run_step(make_arm(10.5), 10.5)
        self.assertEqual(ah.state, "waiting_ready")

        # After 1.0s settle -> homing_r first (op=1, axis=2)
        c1 = run_step(make_arm(11.1), 11.1)
        self.assertEqual(ah.state, "homing_r")
        self.assertEqual(c1, [{"op": 1, "axis": 2}])

        # While homing R, must not start X or Z yet
        c2 = run_step(make_arm(11.6, r_state="HOMING"), 11.6)
        self.assertEqual(c2, [])

        # R homed -> homing_xz together (op=1 on axis=1 and axis=0 simultaneously!)
        c3 = run_step(make_arm(12.5, r_homed=True), 12.5)
        self.assertEqual(ah.state, "homing_xz")
        self.assertEqual(c3, [{"op": 1, "axis": 1}, {"op": 1, "axis": 0}])

        # While only X finished and Z still homing, wait in homing_xz
        c4 = run_step(make_arm(13.5, r_homed=True, x_homed=True, z_state="HOMING"), 13.5)
        self.assertEqual(ah.state, "homing_xz")
        self.assertEqual(c4, [])

        # Both X and Z homed -> restoring_limits (op=13, axis=0, target=160.0)
        c5 = run_step(make_arm(16.0, x_homed=True, z_homed=True, r_homed=True, z_max=144.7), 16.0)
        self.assertEqual(ah.state, "restoring_limits")
        self.assertEqual(c5, [{"op": 13, "axis": 0, "target_cmm": 16000}])

        # Limit restored -> lifting_z (op=2, axis=0, target=150.0, accel=320)
        c6 = run_step(make_arm(16.3, x_homed=True, z_homed=True, r_homed=True, z_max=160.0, z_pos=1.5), 16.3)
        self.assertEqual(ah.state, "lifting_z")
        self.assertEqual(c6[0]["op"], 2)
        self.assertEqual(c6[0]["axis"], 0)
        self.assertEqual(c6[0]["target_cmm"], 15000)
        self.assertEqual(c6[0]["accel"], 320)

        # Arrived at 150.0 -> done
        c7 = run_step(make_arm(18.0, x_homed=True, z_homed=True, r_homed=True, z_max=160.0, z_pos=150.0), 18.0)
        self.assertEqual(c7, [])
        self.assertEqual(ah.state, "done")
        self.assertEqual(ah.reason, "auto_home_completed")
        self.assertTrue(all(c["op"] != 8 for c in emitted))

    def test_manual_home_rotates_r_back_to_zero_first_then_homes_xz_together(self):
        ah = ArmAutoHomer()
        ah.configure(lift_after_home=True, lift_z_mm=150.0)
        ah.start_manual(10.0, force_all=True)

        # Already homed at R=120°, Z=150mm -> rotate R back to 0° first (op=2, axis=2)
        c1 = ah.step(
            make_arm(10.0, z_homed=True, x_homed=True, r_homed=True, z_pos=150.0, x_pos=40.0, r_pos=120.0),
            False, True, 10.0, saved_z_max=160.0,
        )
        self.assertEqual(ah.state, "homing_r")
        self.assertEqual(c1, [{"op": 2, "axis": 2, "target_cmm": 0, "speed": 750, "accel": 100}])

        # While R is rotating at 45°
        c2 = ah.step(
            make_arm(11.0, z_homed=True, x_homed=True, r_homed=True, z_pos=150.0, x_pos=40.0, r_pos=45.0, r_state="MOVING"),
            False, True, 11.0, saved_z_max=160.0,
        )
        self.assertEqual(c2, [])

        # R reached 0° -> now home X and Z together!
        c3 = ah.step(
            make_arm(12.2, z_homed=True, x_homed=True, r_homed=True, z_pos=150.0, x_pos=40.0, r_pos=0.2),
            False, True, 12.2, saved_z_max=160.0,
        )
        self.assertEqual(ah.state, "homing_xz")
        self.assertEqual(c3, [{"op": 1, "axis": 1}, {"op": 1, "axis": 0}])

    def test_already_homed_at_startup_emits_zero_commands(self):
        ah = ArmAutoHomer()
        cmds = ah.step(
            make_arm(5.0, z_homed=True, x_homed=True, r_homed=True, z_pos=150.0, z_max=160.0),
            False, True, 5.0, saved_z_max=160.0,
        )
        self.assertEqual(cmds, [])
        self.assertEqual(ah.state, "done")
        self.assertEqual(ah.reason, "already_homed")

    def test_stm32_reboot_retriggers_auto_homing(self):
        ah = ArmAutoHomer()
        ah.configure(settle_s=0.5, lift_after_home=False)
        # First observe already homed
        ah.step(make_arm(1.0, z_homed=True, x_homed=True, r_homed=True), False, True, 1.0)
        self.assertEqual(ah.state, "done")

        # STM32 resets -> all axes report homed=False
        ah.step(make_arm(2.0, z_homed=False, x_homed=False, r_homed=False), False, True, 2.0)
        self.assertEqual(ah.state, "waiting_ready")
        cmds = ah.step(make_arm(2.6, z_homed=False, x_homed=False, r_homed=False), False, True, 2.6)
        self.assertEqual(ah.state, "homing_r")
        self.assertEqual(cmds, [{"op": 1, "axis": 2}])

    def test_fault_estop_and_manual_abort_stop_cleanly(self):
        ah = ArmAutoHomer()
        ah.configure(settle_s=0.2)
        ah.step(make_arm(1.0), False, True, 1.0)
        ah.step(make_arm(1.3), False, True, 1.3)
        self.assertEqual(ah.state, "homing_r")

        # Estop aborts and never auto-retries
        ah.step(make_arm(1.5), True, True, 1.5)
        self.assertEqual(ah.state, "aborted")
        self.assertEqual(ah.reason, "emergency_stop")
        cmds_after = ah.step(make_arm(2.5), False, True, 2.5)
        self.assertEqual(cmds_after, [])
        self.assertEqual(ah.state, "aborted")

        # Fault puts machine in failed without retry
        ah2 = ArmAutoHomer()
        ah2.configure(settle_s=0.1)
        ah2.step(make_arm(1.0), False, True, 1.0)
        ah2.step(make_arm(1.2), False, True, 1.2)
        self.assertEqual(ah2.state, "homing_r")
        ah2.step(make_arm(1.4, r_state="FAULT", fault=1), False, True, 1.4)
        self.assertEqual(ah2.state, "failed")
        self.assertEqual(ah2.step(make_arm(2.0), False, True, 2.0), [])

        # Manual abort halts cleanly
        ah3 = ArmAutoHomer()
        ah3.start_manual(10.0, force_all=True)
        ah3.abort("user_stop")
        self.assertEqual(ah3.state, "aborted")
        self.assertEqual(ah3.step(make_arm(10.5), False, True, 10.5), [])

    def test_default_homing_stays_at_z_zero_without_lifting(self):
        ah = ArmAutoHomer()
        self.assertFalse(ah.lift_after_home)
        emitted = []
        ah.start_manual(1.0, force_all=True)

        c1 = ah.step(make_arm(1.0, r_pos=25.0, z_pos=100.0, z_homed=True, x_homed=True, r_homed=True), False, True, 1.0, saved_z_max=160.0)
        emitted.extend(c1)
        self.assertEqual(ah.state, "homing_r")

        c2 = ah.step(make_arm(2.0, r_pos=0.0, z_pos=100.0, z_homed=True, x_homed=True, r_homed=True), False, True, 2.0, saved_z_max=160.0)
        emitted.extend(c2)
        self.assertEqual(ah.state, "homing_xz")

        c3 = ah.step(make_arm(3.0, r_pos=0.0, z_pos=0.0, z_homed=True, x_homed=True, r_homed=True, z_max=160.0), False, True, 3.0, saved_z_max=160.0)
        emitted.extend(c3)
        self.assertEqual(ah.state, "done")
        self.assertFalse(any(c["op"] == 2 and c["axis"] == 0 for c in emitted))


if __name__ == "__main__":
    unittest.main()
