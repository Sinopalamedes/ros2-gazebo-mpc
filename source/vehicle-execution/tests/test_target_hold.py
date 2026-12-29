import unittest
from vehicle_execution.control import Config,State,create_controller


class TargetHoldTests(unittest.TestCase):
    def test_recovery_can_accelerate_without_predicting_continued_overspeed(self):
        old=create_controller('baseline',{'reference_mode':'arc_length'})
        new=create_controller('baseline',dict(reference_mode='arc_length',acceleration_profile='target_hold'))
        cfg=Config();state=State(x_m=2,speed_mps=.6);path=[[0,0],[12,0]]
        old_a,_,_=old(state,path,0,cfg,desired_speed_mps=.8)
        a,_,d=new(state,path,0,cfg,desired_speed_mps=.8)
        self.assertGreater(a,old_a)
        self.assertLessEqual(a,cfg.max_accel)
        self.assertTrue(any(c['target_reached_step'] is not None for c in d['candidate_costs']))

    def test_first_control_is_clipped_to_target_when_only_small_gap_remains(self):
        fn=create_controller('baseline',dict(reference_mode='arc_length',acceleration_profile='target_hold'))
        a,_,_=fn(State(x_m=2,speed_mps=.79),[[0,0],[12,0]],0,Config(),desired_speed_mps=.8)
        self.assertGreater(a,0)
        self.assertLessEqual(.79+a*.1,.8+1e-12)

    def test_default_is_constant_and_invalid_profile_is_rejected(self):
        fn=create_controller('baseline')
        self.assertEqual(fn(State(),[[0,0],[12,0]],0,Config())[2]['acceleration_profile'],'constant')
        for settings in (dict(reference_mode='legacy_index',acceleration_profile='target_hold'),
                         dict(reference_mode='arc_length',acceleration_profile='unknown')):
            with self.assertRaises(ValueError):create_controller('baseline',settings)

    def test_decelerating_candidate_and_low_speed_start_remain_bounded(self):
        fn=create_controller('baseline',dict(reference_mode='arc_length',acceleration_profile='target_hold'))
        for speed,target in ((0,.2),(.9,.3),(.3,.3)):
            a,steer,d=fn(State(x_m=2,speed_mps=speed),[[0,0],[12,0]],0,Config(),desired_speed_mps=target)
            self.assertLessEqual(abs(a),1)
            self.assertLessEqual(abs(steer),.08+1e-12)
            for candidate in d['candidate_costs']:
                self.assertLessEqual(abs(candidate['acceleration_mps2']),1)
