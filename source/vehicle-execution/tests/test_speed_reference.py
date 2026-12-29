import math
import unittest
from vehicle_execution.control import Config,State,create_controller
from vehicle_execution.control.speed_reference import curve_speed_limit


def arc(radius,sign=1,count=40):
    return [[radius*math.sin(i*math.pi/2/count),sign*radius*(1-math.cos(i*math.pi/2/count))] for i in range(count+1)]


class SpeedReferenceTests(unittest.TestCase):
    def test_envelope_anticipates_window_without_raising_old_cap(self):
        path=[[i/20,0] for i in range(81)]+[[4+x,y] for x,y in arc(3,count=60)[1:]]
        cfg=Config()
        values=[]
        for i in range(101):
            state=State(x_m=i*.04)
            old=curve_speed_limit(state,path,cfg,.1,1.01)[0]
            new=curve_speed_limit(state,path,cfg,.1,1.01,'braking_envelope')[0]
            self.assertLessEqual(new,old+1e-12)
            values.append(new)
        self.assertTrue(all(a>=b-1e-10 for a,b in zip(values,values[1:])))
        self.assertTrue(any(.31<v<.99 for v in values))
        # The pre-window transition obeys the configured spatial braking bound.
        self.assertTrue(all(a*a-b*b<=2*cfg.max_accel*.04+1e-9 for a,b in zip(values,values[1:])))

    def test_envelope_mirror_duplicates_and_settings(self):
        points=arc(3);points.insert(2,points[1])
        for sign in (-1,1):
            mirrored=[[x,sign*y] for x,y in points]
            self.assertAlmostEqual(curve_speed_limit(State(),mirrored,Config(),.1,1.01,'braking_envelope')[0],.3/1.01)
        for profile in ('bad',True):
            with self.assertRaises(ValueError):curve_speed_limit(State(),points,Config(),.1,1.01,profile)
        with self.assertRaises(ValueError):create_controller(settings={'reference_mode':'arc_length','curve_speed_profile':'braking_envelope'})
        settings=dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=1.01,curve_speed_profile='braking_envelope')
        self.assertEqual(create_controller(settings=settings)(State(),points,0,Config())[2]['curve_speed_profile'],'braking_envelope')

    def test_straight_keeps_speed_and_mirrored_resampled_arcs_match(self):
        self.assertEqual(curve_speed_limit(State(),[[0,0],[12,0]],Config(),.1,1.01)[0],1)
        for count in (10,40,100):
            for sign in (-1,1):
                value,diag=curve_speed_limit(State(),arc(3,sign,count),Config(),.1,1.01)
                self.assertAlmostEqual(value,.3/1.01,places=10)
                self.assertAlmostEqual(diag['curve_curvature_inv_m'],1/3,places=10)

    def test_future_bend_limits_speed_before_entry(self):
        path=[[0,0],[1,0],[2,0],[3,0],[3,1],[3,2]]
        near=curve_speed_limit(State(x_m=2),path,Config(),.1,1.01)[0]
        far=curve_speed_limit(State(x_m=-2),path,Config(),.1,1.01)[0]
        self.assertLess(near,far)

    def test_optional_profile_sets_online_target_and_preserves_legacy(self):
        fn=create_controller('baseline',dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=1.01))
        accel,_,diag=fn(State(),arc(3),0,Config())
        self.assertAlmostEqual(diag['target_speed_mps'],.3/1.01,places=10)
        self.assertGreater(accel,0)
        self.assertLessEqual(accel,Config().max_accel)
        self.assertTrue(any(0<c['acceleration_mps2']<1 for c in diag['candidate_costs']))
        self.assertNotIn('curve_speed_limit_mps',create_controller()(State(),arc(3),0,Config())[2])

    def test_invalid_settings_and_duplicate_geometry(self):
        for settings in ({'reference_mode':'arc_length','steering_response_s':1},
            dict(reference_mode='legacy_index',curve_heading_budget_rad=.1,steering_response_s=1),
            dict(reference_mode='arc_length',curve_heading_budget_rad=True,steering_response_s=1),
            dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=float('nan'))):
            with self.assertRaises(ValueError):create_controller('baseline',settings)
        points=arc(3);points.insert(2,points[1])
        self.assertAlmostEqual(curve_speed_limit(State(),points,Config(),.1,1.01)[0],.3/1.01)
