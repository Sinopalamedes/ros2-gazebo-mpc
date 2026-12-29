import math
import unittest
from vehicle_execution.control import Config,State,create_controller
from vehicle_execution.control.model import advance_steering_lag,advance


class FcsSteeringPredictionTests(unittest.TestCase):
    def settings(self):
        return dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=1.01,
                    acceleration_profile='target_hold',steering_prediction='first_order')

    def test_first_order_prediction_matches_response_and_midpoint_integration(self):
        state=State(speed_mps=1);cfg=Config()
        predicted,steer=advance_steering_lag(state,0,.3,0,cfg,1)
        self.assertAlmostEqual(steer,.3*(1-math.exp(-.1)))
        self.assertAlmostEqual(predicted.yaw_rad,math.tan(steer/2)*.1)
        self.assertLess(predicted.yaw_rad,advance(state,0,.3,cfg).yaw_rad)

    def test_actual_steer_changes_correction_direction(self):
        fn=create_controller('baseline',self.settings());path=[[0,0],[12,0]]
        left=fn(State(x_m=2,speed_mps=.8),path,0,Config(),desired_speed_mps=.8,measured_steer=.3)
        right=fn(State(x_m=2,speed_mps=.8),path,0,Config(),desired_speed_mps=.8,measured_steer=-.3)
        self.assertLess(left[1],0);self.assertGreater(right[1],0)
        self.assertAlmostEqual(left[1],-right[1])

    def test_missing_or_invalid_feedback_cannot_be_replaced_with_zero(self):
        fn=create_controller('baseline',self.settings())
        self.assertTrue(fn.requires_measured_steer)
        for value in (None,True,float('nan'),.8):
            with self.assertRaisesRegex(ValueError,'STEERING_FEEDBACK'):
                fn(State(),[[0,0],[12,0]],0,Config(),measured_steer=value)
        with self.assertRaises(ValueError):
            create_controller('baseline',dict(reference_mode='arc_length',steering_prediction='first_order'))
