import unittest
from vehicle_execution.control import Config, State, create_controller


class GoalMarginTests(unittest.TestCase):
    def test_explicit_margin_changes_target_not_default(self):
        common=dict(reference_mode='arc_length',acceleration_profile='target_hold')
        baseline=create_controller('baseline',common)
        candidate=create_controller('baseline',dict(common,goal_margin_m=.02))
        args=(State(.94,0,0,0),[[0,0],[1,0]],0.,Config())
        self.assertEqual(baseline(*args)[2]['target_speed_mps'],0.)
        self.assertGreater(candidate(*args)[2]['target_speed_mps'],0.)

    def test_invalid_margins_rejected(self):
        for value in (-1,.1,float('nan'),True):
            with self.assertRaises(ValueError):
                create_controller('baseline',dict(reference_mode='arc_length',goal_margin_m=value))
