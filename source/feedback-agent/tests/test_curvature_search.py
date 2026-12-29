import math
import unittest
from feedback_agent.planning.curvature_search import search
from feedback_agent.demo.lab_gazebo import physical_case
from feedback_agent.planning.lab import make_case,path_metrics
from feedback_agent.planning.navigation import plan


class CurvatureSearchTests(unittest.TestCase):
    def test_guided_straight_succeeds_and_binds_reference(self):
        case=make_case('open',11);guide=[[0.,0.],[8.,0.]]
        result=search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],guide=guide,guide_limit_m=.75)
        self.assertEqual(result['status'],'found')
        self.assertTrue(result['guide_constrained'])
        from feedback_agent.planning.geometry import digest
        self.assertEqual(result['guide_sha256'],digest(guide))
        self.assertLessEqual(path_metrics(result['poses'],guide)['guide_max_m'],.75)

    def test_guide_changes_shortcut_acceptance_for_same_endpoints(self):
        case=make_case('open',11)
        guide=[[0.,0.],[0.,2.],[8.,2.],[8.,0.]]
        plain=search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.])
        self.assertEqual(plain['status'],'found')
        self.assertGreater(path_metrics(plain['poses'],guide)['guide_max_m'],.5)
        guided=search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],
                      guide=guide,guide_limit_m=.5,seconds=.5)
        if guided['status']=='found':
            self.assertLessEqual(path_metrics(guided['poses'],guide)['guide_max_m'],.5+1e-9)
        else:self.assertEqual(guided['poses'],[])
        self.assertTrue(guided['guide_constrained'])

    def test_invalid_guides_rejected_and_outside_start_explicit(self):
        case=make_case('open',11)
        for guide,limit in [([[0.,0.]],.75),([[0.,0.],[8.,0.]],None),
                            ([[0.,0.],[8.,0.]],True),(None,.75)]:
            with self.assertRaisesRegex(ValueError,'INVALID_SEARCH_GUIDE'):
                search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],guide=guide,guide_limit_m=limit)
        result=search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],
                      guide=[[0.,2.],[8.,2.]],guide_limit_m=.5)
        self.assertEqual(result['reason'],'START_OUTSIDE_GUIDE_BAND')

    def test_navigation_curvature_consumes_global_reference(self):
        case=make_case('open',11)
        result=plan(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],
                    dict(local_planner='curvature_hybrid_astar'))
        self.assertEqual(result['status'],'found')
        self.assertTrue(result['local_plan']['guide_constrained'])
        from feedback_agent.planning.geometry import digest
        self.assertEqual(result['local_plan']['guide_sha256'],digest(result['global_plan']['poses']))

    def test_straight_candidate_is_valid_without_curvature_wiggle(self):
        case=make_case('open',11)
        result=search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.])
        self.assertEqual(result['status'],'found')
        self.assertEqual(result['validation']['status'],'valid')
        self.assertTrue(result['zero_start_curvature_assumed'])
        self.assertLess(path_metrics(result['poses'],[[0,0],[8,0]])['curvature_max_per_m'],1e-8)

    def test_budget_is_checked_before_search(self):
        case=make_case('open',11)
        for seconds in (True,-1,math.inf):
            with self.assertRaisesRegex(ValueError,'INVALID_SEARCH_BUDGET'):
                search(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],seconds=seconds)

    def test_seed29_has_independently_valid_reference_with_less_curvature_variation(self):
        case=physical_case('obstacle',29);b=case['road_scene_bundle'];vehicle=make_case('open',11)['vehicle']
        old=plan(b['local_grid'],vehicle,b['start_pose'],b['goal_xy_m'])
        new=plan(b['local_grid'],vehicle,b['start_pose'],b['goal_xy_m'],dict(local_planner='curvature_hybrid_astar'))
        self.assertEqual(new['status'],'found',new['reason'])
        self.assertEqual(new['runtime_validation']['status'],'valid')
        guide=old['global_plan']['poses']
        self.assertLess(path_metrics(new['local_plan']['poses'],guide)['curvature_total_variation_per_m'],
                        path_metrics(old['local_plan']['poses'],guide)['curvature_total_variation_per_m'])


if __name__=='__main__':unittest.main()
