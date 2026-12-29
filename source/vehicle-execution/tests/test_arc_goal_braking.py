import unittest
from vehicle_execution.control import Config,State
from vehicle_execution.control.mpc import control


class ArcGoalBrakingTests(unittest.TestCase):
    def test_arc_braking_reserves_one_feedback_cycle(self):
        result=control(State(x_m=7.75,speed_mps=.5),[[0.,0.],[8.,0.]],0.,Config(),
                       reference_mode='arc_length',desired_speed_mps=.5)
        self.assertLess(result[2]['target_speed_mps'],.5)
        self.assertAlmostEqual(result[2]['braking_delay_margin_m'],.05)

    def test_lateral_error_does_not_hide_near_terminal_progress(self):
        state=State(x_m=7.97,y_m=.23,speed_mps=.5)
        result=control(state,[[0.,0.],[8.,0.]],0.,Config(),reference_mode='arc_length',desired_speed_mps=.5)
        self.assertEqual(result[2]['target_speed_mps'],0.)
        self.assertAlmostEqual(result[2]['braking_remaining_m'],.03)
        self.assertLess(result[0],0.)

    def test_past_goal_cannot_raise_braking_target_again(self):
        result=control(State(x_m=8.3,y_m=.2,speed_mps=.3),[[0.,0.],[8.,0.]],0.,Config(),
                       reference_mode='arc_length',desired_speed_mps=.5)
        self.assertEqual(result[2]['target_speed_mps'],0.)
        self.assertEqual(result[2]['braking_remaining_m'],0.)
        self.assertLess(result[0],0.)

    def test_legacy_radial_braking_behavior_is_unchanged(self):
        result=control(State(x_m=8.3,y_m=.2,speed_mps=.3),[[0.,0.],[8.,0.]],0.,Config(),desired_speed_mps=.5)
        self.assertEqual(result[2]['target_speed_mps'],.5)

    def test_rotated_reference_uses_arc_progress_and_straight_still_cruises(self):
        result=control(State(x_m=.2,y_m=7.97,yaw_rad=1.5707963267948966,speed_mps=.5),
                       [[0.,0.],[0.,8.]],0.,Config(),reference_mode='arc_length',desired_speed_mps=.5)
        self.assertEqual(result[2]['target_speed_mps'],0.)
        cruising=control(State(x_m=2.,speed_mps=.5),[[0.,0.],[8.,0.]],0.,Config(),reference_mode='arc_length',desired_speed_mps=.5)
        self.assertEqual(cruising[2]['target_speed_mps'],.5)


if __name__=='__main__':unittest.main()
