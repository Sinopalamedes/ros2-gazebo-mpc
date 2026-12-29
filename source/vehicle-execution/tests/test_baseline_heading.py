import math
import unittest
from vehicle_execution.control import Config,State,create_controller
from vehicle_execution.control.mpc import control


class BaselineHeadingTests(unittest.TestCase):
    def test_pose_objective_reduces_predicted_heading_error(self):
        state=State(y_m=.1,yaw_rad=.15,speed_mps=.5);path=[[0.,0.],[10.,0.]]
        plain=control(state,path,0.,Config(),reference_mode='arc_length',desired_speed_mps=.5)
        pose=control(state,path,0.,Config(),reference_mode='arc_length',desired_speed_mps=.5,heading_weight=1.)
        self.assertEqual(pose[2]['heading_weight'],1.)
        self.assertGreater(pose[2]['candidate_costs'][0]['heading_cost'],0.)
        for c in pose[2]['candidate_costs']:
            self.assertAlmostEqual(c['total_cost'],c['position_cost']+c['speed_cost']+c['heading_cost']+.05*c['steer_rad']**2)
        self.assertLess(pose[1],0.)
        self.assertEqual(plain[2]['heading_weight'],0.)

    def test_explicit_factory_and_invalid_settings(self):
        chosen=create_controller('baseline',dict(reference_mode='arc_length',heading_weight=1.))
        self.assertEqual(chosen(State(),[[0,0],[8,0]],0.,Config())[2]['heading_weight'],1.)
        for weight in (True,-1,math.inf,11):
            with self.assertRaises(ValueError):
                control(State(),[[0,0],[8,0]],0.,Config(),reference_mode='arc_length',heading_weight=weight)
        with self.assertRaises(ValueError):
            create_controller('baseline',dict(heading_weight=1.))

    def test_rotated_path_wrap_has_same_control_decision(self):
        a=control(State(yaw_rad=.1,speed_mps=.4),[[0,0],[8,0]],0.,Config(),reference_mode='arc_length',heading_weight=1.)
        b=control(State(yaw_rad=math.pi+.1,speed_mps=.4),[[0,0],[-8,0]],0.,Config(),reference_mode='arc_length',heading_weight=1.)
        self.assertAlmostEqual(a[0],b[0])
        self.assertAlmostEqual(a[1],b[1])


if __name__=='__main__':unittest.main()
