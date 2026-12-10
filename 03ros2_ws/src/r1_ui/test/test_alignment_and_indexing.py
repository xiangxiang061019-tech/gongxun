from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from r1_ui.turntable_alignment import CircleGate, StopGate, alignment_velocity
from r1_ui.tray_cal import indexed_slots


def circle(u=600, v=120, **updates):
    result=dict(detected=True,stable=True,confidence=.85,visible_arc_deg=160,
                fit_rms_px=1.5,center_x_px=u,center_y_px=v,radius_px=750)
    result.update(updates)
    return result


class AlignmentRegression(unittest.TestCase):
    def test_real_measured_axes_reduce_errors(self):
        for eu,ev in [(100,0),(0,100),(-80,60),(120,-180)]:
            vx,vy=alignment_velocity(eu,ev,1,20)
            du=5.3*vx+.64*vy
            dv=.9*vx-5.1*vy
            self.assertLess(eu*du+ev*dv,0)
            self.assertLessEqual((vx*vx+vy*vy)**.5,20.00001)

    def test_jump_does_not_replace_anchor_and_duplicates_cannot_confirm(self):
        g=CircleGate()
        self.assertFalse(g.update(circle(),10,10,9))
        self.assertFalse(g.update(circle(),10,10.02,9))
        self.assertFalse(g.update(circle(),10.03,10.03,9))
        self.assertTrue(g.update(circle(),10.06,10.06,9))
        self.assertFalse(g.update(circle(v=800),10.09,10.09,9))
        self.assertEqual(g.reason,'circle_jump_rejected')
        self.assertEqual(g.anchor[:2],(600,120))
        for i in range(3): accepted=g.update(circle(v=121),10.12+.03*i,10.12+.03*i,9)
        self.assertTrue(accepted)

    def test_bad_fit_unstable_stale_and_nan_never_qualify(self):
        for bad in [circle(stable=False),circle(fit_rms_px=5),circle(confidence=.4),
                    circle(visible_arc_deg=40),circle(u=float('nan'))]:
            g=CircleGate()
            for i in range(10): self.assertFalse(g.update(bad,10+.03*i,10+.03*i,9))
        self.assertFalse(CircleGate().update(circle(),9,10,8))

    def test_motion_or_missing_odometry_resets_stop_confirmation(self):
        g=StopGate()
        for i in range(15): self.assertFalse(g.update((i*2,0,0),i*.03))
        self.assertFalse(g.update(None,.46))
        for i in range(10): self.assertFalse(g.update((30,0,0),1+i*.03))
        self.assertTrue(g.update((30,0,0),1.36))


class TrayIndexingRegression(unittest.TestCase):
    def test_sixty_degree_both_directions_without_cumulative_rounding(self):
        self.assertEqual(indexed_slots(2048,60,1),{'0':2048,'1':2731,'2':3413})
        self.assertEqual(indexed_slots(2048,60,-1),{'0':2048,'1':1365,'2':683})
    def test_out_of_range_and_invalid_parameters_are_rejected(self):
        for args in [(3900,60,1),(100,60,-1),(2048,float('nan'),1),(2048,60,0)]:
            with self.assertRaises(ValueError):indexed_slots(*args)


if __name__=='__main__':unittest.main()
