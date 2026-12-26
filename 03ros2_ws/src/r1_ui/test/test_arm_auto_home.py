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
    def setUp(self):
        self.h = ArmAutoHomer()
        self.h.configure(settle_s=.5)
        self.xz = [{"op":1, "axis":1}, {"op":1, "axis":0}]

    def tick(self, now, *, saved=166., busy=(), gate=75., **arm):
        cmds = self.h.step(make_arm(now, **arm), False, True, now,
                           busy_axes=busy, saved_z_max=saved, rotate_min_z_mm=gate)
        self.assertFalse(any(c["op"] == 8 for c in cmds))
        return cmds

    def boot(self):
        self.assertEqual(self.tick(0.), [])
        self.assertEqual(self.tick(.3), [])
        self.assertEqual(self.tick(.6), [{"op":13, "axis":0, "target_cmm":16600}])
        self.assertEqual(self.tick(.7), [])
        self.assertEqual(self.tick(.8, z_max=166, busy=(0,)), [])
        self.assertEqual(self.tick(.9, z_max=166), self.xz)
        self.assertEqual(self.tick(1., z_max=166, z_state="HOMING", x_homed=True), [])

    def test_restore_before_parallel_home_then_r_top_no_lift(self):
        self.h.configure(lift_after_home=True, lift_z_mm=189)
        self.boot()
        args = dict(z_homed=True,x_homed=True,z_pos=166.,z_max=166.)
        self.assertEqual(self.tick(2.,**args),[{"op":1,"axis":2}])
        self.assertEqual(self.tick(2.3, r_homed=True,**args),[])
        self.assertEqual(self.h.state,"done")

    def test_legacy_bottom_lifts_only_when_needed(self):
        self.h.configure(lift_after_home=True, lift_z_mm=133)
        self.boot()
        args = dict(z_homed=True,x_homed=True,z_max=166.)
        cmd, = self.tick(2.,**args)
        self.assertEqual((cmd["op"],cmd["axis"],cmd["target_cmm"]),(2,0,13300))
        self.assertEqual(self.tick(2.1,z_state="MOVING",**args),[])
        self.assertEqual(self.tick(3.,z_pos=133.,**args),[{"op":1,"axis":2}])
        self.assertEqual(self.tick(3.2,z_pos=133.,r_homed=True,**args),[])
        self.assertEqual(self.h.state,"done")

    def test_legacy_default_soft_r_no_motion(self):
        self.boot()
        self.assertEqual(self.tick(2.,z_homed=True,x_homed=True,z_max=166.),
                         [{"op":1,"axis":2}])

    def test_manual_rotation_waits_for_user_clearance_on_legacy(self):
        self.h.start_manual()
        args = dict(z_homed=True,x_homed=True,r_homed=True,r_pos=20,z_max=166,gate=82)
        self.assertEqual(self.tick(.1,**args)[0]["op"],13)
        self.assertEqual(self.tick(.2,**args),self.xz)
        self.assertEqual(self.tick(.3,z_max=166,x_state="HOMING",z_state="HOMING",r_homed=True),[])
        cmd, = self.tick(1.1,**args)
        self.assertEqual((cmd["axis"],cmd["target_cmm"]),(0,8200))
        self.assertEqual(self.tick(1.3,z_pos=81.9,**args),[])
        cmd, = self.tick(1.5,z_pos=82.,**args)
        self.assertEqual((cmd["axis"],cmd["op"],cmd["target_cmm"]),(2,2,0))
        self.assertEqual(self.tick(2.,z_pos=82.,**dict(args, r_pos=0)),[])
        self.assertEqual(self.h.state,"done")

    def test_already_homed_and_stm32_reboot(self):
        self.assertEqual(self.tick(0.,z_homed=True,x_homed=True,r_homed=True),[])
        self.assertEqual(self.h.state,"done")
        self.assertEqual(self.tick(.1),[])
        self.assertEqual(self.tick(.7)[0]["op"],13)

    def test_abort_fault_estop(self):
        self.boot()
        self.assertEqual(self.tick(1.2,fault=1),[])
        self.assertEqual(self.h.state,"failed")
        self.h.start_manual()
        self.assertEqual(self.h.step({},True,False,2.),[])
        self.assertEqual(self.h.state,"aborted")
        self.h.start_manual()
        self.h.abort()
        self.assertEqual(self.tick(3.),[])
        self.assertEqual(self.h.state,"aborted")

    def test_missing_saved_uses_live_and_rejects_middle_reference(self):
        self.h.start_manual()
        self.assertEqual(self.tick(.1,saved=None),self.xz)
        self.assertEqual(self.tick(.9,saved=None,z_homed=True,x_homed=True,z_pos=81.),[])
        self.assertEqual(self.h.reason,"z_home_reference_invalid")

    def test_limit_readback_resolution(self):
        self.h.start_manual()
        self.assertEqual(self.tick(.1,saved=166.14)[0]["target_cmm"],16614)
        self.assertEqual(self.tick(.2,saved=166.14,z_max=166.),[])
        self.assertEqual(self.tick(.3,saved=166.14,z_max=166.1),self.xz)
        self.assertEqual(self.tick(.4,saved=166.14,z_max=140.),[])
        self.assertEqual(self.h.reason,"z_limit_changed")

    def test_active_telemetry_timeout(self):
        self.h.start_manual()
        self.assertEqual(self.h.step(make_arm(.1),False,True,30.),[])
        self.assertEqual(self.h.reason,"telemetry_stale_during_home")


if __name__ == "__main__":
    unittest.main()
