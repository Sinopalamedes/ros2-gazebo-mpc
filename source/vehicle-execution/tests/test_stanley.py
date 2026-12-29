import math
import unittest
import json
from pathlib import Path
from vehicle_execution.control import create_controller,Config,State


class StanleyTests(unittest.TestCase):
    def test_preserves_longitudinal_measured_steering_requirement(self):
        settings=json.loads((Path(__file__).resolve().parents[1]/'configs/baseline-envelope-pose.json').read_text())
        self.assertTrue(create_controller('stanley',settings).requires_measured_steer)
        self.assertFalse(create_controller('stanley').requires_measured_steer)

    def make(self):
        return create_controller('stanley',dict(reference_mode='arc_length',acceleration_profile='target_hold',heading_weight=1.,goal_margin_m=.02))

    def test_cross_track_sign_and_rate_bound(self):
        controller=self.make();cfg=Config(wheelbase=2.8)
        for lateral in (-.2,.2):
            _,steer,diagnostic=controller(State(2,lateral,0,.5),[[0,0],[10,0]],0.,cfg)
            self.assertLess(steer*lateral,0)
            self.assertLessEqual(abs(steer),cfg.steer_rate*cfg.dt)
            self.assertEqual(diagnostic['lateral_controller'],'stanley')

    def test_heading_and_finite_zero_speed(self):
        _,steer,_=self.make()(State(2,0,.1,0),[[0,0],[10,0]],0.,Config())
        self.assertTrue(math.isfinite(steer));self.assertLess(steer,0)

    def test_stop_target_uses_shared_longitudinal(self):
        a,_,diagnostic=self.make()(State(10,0,0,.2),[[0,0],[10,0]],0.,Config())
        self.assertLess(a,0);self.assertEqual(diagnostic['target_speed_mps'],0.)
