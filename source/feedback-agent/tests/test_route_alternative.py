import math
import unittest
from copy import deepcopy
from unittest.mock import patch

from feedback_agent.planning.geometry import digest
from feedback_agent.planning.lab import make_case,path_metrics
from feedback_agent.planning.navigation import plan,clearance_guide_grid
from feedback_agent.planning.road_network import grid_network,route


class RouteAlternativeTests(unittest.TestCase):
    def test_successful_primary_does_not_generate_alternative(self):
        case=make_case('open',11)
        with patch('feedback_agent.planning.navigation.alternative_route',side_effect=AssertionError('unnecessary retry')):
            result=plan(case['map'],case['vehicle'],[0.,0.,0.],[8.,0.],
                        dict(global_planner='clearance_astar',local_planner='curvature_hybrid_astar'))
        self.assertEqual(result['status'],'found')
        self.assertEqual(result['selected_route_attempt'],0)
        self.assertEqual(len(result['route_attempts']),1)

    def test_alternative_generation_failure_does_not_repeat_local_search(self):
        case=make_case('obstacle',29)
        with patch('feedback_agent.planning.curvature_search.search',return_value=dict(status='not_found',reason='TEST_FAILURE',poses=[])) as local:
            with patch('feedback_agent.planning.navigation.alternative_route',return_value=dict(status='not_found',reason='GLOBAL_DIVERSITY_BUDGET',poses=[])):
                result=plan(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],
                            dict(global_planner='clearance_astar',local_planner='curvature_hybrid_astar'))
        self.assertEqual(local.call_count,1)
        self.assertEqual(result['reason'],'TEST_FAILURE')
        self.assertIsNone(result['selected_route_attempt'])
        self.assertEqual(result['route_attempts'][1]['global_plan']['reason'],'GLOBAL_DIVERSITY_BUDGET')
        self.assertIsNone(result['route_attempts'][1]['local_plan'])

    def test_clearance_seed29_selects_locally_valid_alternative(self):
        case=make_case('obstacle',29)
        result=plan(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],
                    dict(global_planner='clearance_astar',local_planner='curvature_hybrid_astar'))
        self.assertEqual(result['status'],'found',result['reason'])
        self.assertEqual(result['selected_route_attempt'],1)
        self.assertEqual(len(result['route_attempts']),2)
        self.assertEqual(result['route_attempts'][0]['local_plan']['status'],'not_found')
        self.assertEqual(result['local_plan']['guide_sha256'],digest(result['global_plan']['poses']))
        self.assertEqual(result['runtime_validation']['status'],'valid')
        self.assertLessEqual(path_metrics(result['local_plan']['poses'],result['global_plan']['poses'])['guide_max_m'],.75)

    def test_original_astar_and_conservative_policy_never_try_alternative(self):
        case=make_case('obstacle',29)
        with patch('feedback_agent.planning.navigation.alternative_route',side_effect=AssertionError('unexpected alternative')):
            result=plan(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],
                        dict(local_planner='curvature_hybrid_astar'))
            self.assertEqual(result['status'],'not_found')
            result=plan(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],
                        dict(global_planner='clearance_astar',local_planner='curvature_hybrid_astar',decision='conservative_stop'))
            self.assertEqual(result['status'],'not_found')

    def test_all_local_failures_preserved_and_no_motion_authorized(self):
        case=make_case('obstacle',29)
        with patch('feedback_agent.planning.curvature_search.search',return_value=dict(status='not_found',reason='TEST_FAILURE',poses=[])):
            result=plan(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],
                        dict(global_planner='clearance_astar',local_planner='curvature_hybrid_astar'))
        self.assertEqual(result['status'],'not_found')
        self.assertFalse(result['execution_authorized'])
        self.assertEqual(result['decision'],'STOP_NO_DISPATCH')
        self.assertEqual(len(result['route_attempts']),2)
        self.assertTrue(all(a['local_plan']['reason']=='TEST_FAILURE' for a in result['route_attempts']))

    def test_alternative_preserves_input_and_separates_length_from_cost(self):
        from feedback_agent.planning.route_alternative import alternative_route
        case=make_case('obstacle',29);grid=clearance_guide_grid(case['map'],case['vehicle'])[0];before=deepcopy(grid)
        primary=route(grid_network(grid),case['start_pose'][:2],case['goal_xy_m'],snap_limit_m=.25)
        result=alternative_route(grid,case['start_pose'][:2],case['goal_xy_m'],primary['poses'])
        self.assertEqual(result['status'],'found')
        self.assertEqual(grid,before)
        self.assertNotEqual(result['poses'],primary['poses'])
        length=sum(math.dist(a,b) for a,b in zip(result['poses'],result['poses'][1:]))
        self.assertAlmostEqual(result['length_m'],length)
        self.assertGreater(result['search_cost'],length)
        self.assertEqual(result['avoided_guide_sha256'],digest(primary['poses']))
        self.assertFalse(result['execution_authorized'])

    def test_alternative_budget_and_invalid_parameters(self):
        from feedback_agent.planning.route_alternative import alternative_route
        case=make_case('open',11)
        for seconds in (True,-1,math.inf):
            with self.assertRaisesRegex(ValueError,'INVALID_ALTERNATIVE_BUDGET'):
                alternative_route(case['map'],[0,0],[8,0],[[0,0],[8,0]],seconds=seconds)
        with patch('feedback_agent.planning.route_alternative.time.monotonic',side_effect=[0.,3.]):
            result=alternative_route(case['map'],[0,0],[8,0],[[0,0],[8,0]])
        self.assertEqual(result['reason'],'GLOBAL_DIVERSITY_BUDGET')
        self.assertEqual(result['poses'],[])


if __name__=='__main__':unittest.main()
