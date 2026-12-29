import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from feedback_agent.planning.lab import make_case, path_metrics, run_matrix, replay
from feedback_agent.demo.gazebo_scenarios import position_spread
from feedback_agent.planning.search import search


class PlanningLabTests(unittest.TestCase):
    def test_seed_recreates_input_without_global_random_state(self):
        import random
        random.seed(9)
        before = random.getstate()
        self.assertEqual(make_case('obstacle', 42), make_case('obstacle', 42))
        self.assertNotEqual(make_case('obstacle', 42), make_case('obstacle', 43))
        self.assertEqual(before, random.getstate())

    def test_invalid_seed_and_family_rejected(self):
        for seed in (-1, True, 2**32):
            with self.assertRaises(ValueError): make_case('open', seed)
        with self.assertRaises(ValueError): make_case('unknown', 0)

    def test_polyline_distance_uses_segments_not_sparse_vertices(self):
        result = path_metrics([[0, 0, 0], [5, 0, 0], [10, 0, 0]], [[0, 0], [10, 0]])
        self.assertAlmostEqual(result['guide_max_m'], 0)
        self.assertAlmostEqual(result['length_m'], 10)
        self.assertAlmostEqual(result['curvature_max_per_m'], 0)

    def test_curvature_variation_preserves_turn_direction(self):
        result=path_metrics([[0,0,0],[1,0,.1],[2,0,0]],[[0,0],[2,0]])
        self.assertAlmostEqual(result['curvature_total_variation_per_m'],.2)

    def test_narrow_seed_changes_physical_map_not_only_metadata(self):
        self.assertNotEqual(make_case('narrow',11)['map']['cells'],make_case('narrow',29)['map']['cells'])

    def test_opposite_equal_radial_errors_are_not_repeatable(self):
        self.assertAlmostEqual(position_spread([[.1, 0], [-.1, 0]]), .2)
        self.assertIsNone(position_spread([[.1, 0], None]))
        self.assertIsNone(position_spread([[math.nan, 0], [0, 0]]))

    def test_guided_search_does_not_accept_first_arc_outside_guide_band(self):
        case = make_case('open', 11)
        start, goal = [0., 0., 0.], [8., 3.]
        guide = [[0.,0.], [3.,0.], [8.,3.]]
        result = search(case['map'],case['vehicle'],start,goal,seconds=3.,
                        guide=guide, guide_limit_m=.65)
        # Failure remains permissible; accepting an out-of-band direct shortcut is not.
        if result['status']=='found':
            self.assertLessEqual(path_metrics(result['poses'],guide)['guide_max_m'],.65+1e-9)
        self.assertEqual(result['guide_limit_m'],.65)

    def test_invalid_guide_rejected_before_search(self):
        case=make_case('open',11)
        with self.assertRaisesRegex(ValueError,'INVALID_SEARCH_GUIDE'):
            search(case['map'],case['vehicle'],case['start_pose'],case['goal_xy_m'],guide=[[0,0]],guide_limit_m=.5)

    def test_gazebo_case_uses_selected_navigation_pipeline(self):
        from feedback_agent.demo.gazebo import prepare_case_path
        case=make_case('open',11)
        result=prepare_case_path(case['map'],case['vehicle'],[0.,0.,0.],[8.,3.],
                                 dict(navigation_selection=dict(global_planner='dijkstra',local_planner='guided_hybrid_astar')))
        self.assertEqual(result['navigation']['selection']['global_planner'],'dijkstra')
        self.assertTrue(result['guide_constrained'])
        self.assertEqual(result['status'],'found')

    def test_runtime_isolation_domain_is_bounded_and_recorded(self):
        from feedback_agent.demo.runtime import Runtime
        with TemporaryDirectory() as directory:
            for value in (-1,True,233):
                with self.assertRaisesRegex(ValueError,'INVALID_ROS_DOMAIN'):
                    Runtime(directory,headless=True,ros_domain=value)
            runtime=Runtime(directory,headless=True,ros_domain=148)
            try: self.assertEqual(runtime.ros_domain,148)
            finally: runtime.close()

    def test_planner_exception_remains_reportable_failure(self):
        with TemporaryDirectory() as directory:
            with patch('feedback_agent.planning.lab.evaluate',side_effect=RuntimeError('probe')):
                output=Path(directory)/'run'
                result=run_matrix(output,['open'],[11],repeats=1,selections=[{}])
            self.assertFalse(result['safety_passed'])
            self.assertEqual(result['runs'][0]['status'],'error')
            self.assertTrue((output/'report.html').is_file())

    def test_runtime_rejects_reconnecting_different_domain(self):
        import json
        from feedback_agent.demo.runtime import Runtime
        with TemporaryDirectory() as directory:
            (Path(directory)/'provider.json').write_text(json.dumps(dict(ros_domain=147)))
            runtime=Runtime(directory,headless=True,ros_domain=148)
            try:
                with self.assertRaisesRegex(ValueError,'P1_ROS_DOMAIN_MISMATCH'):runtime.connect()
            finally:runtime.close()

    def test_clearance_global_guide_does_not_double_inflate_runtime_map(self):
        from copy import deepcopy
        from feedback_agent.demo.gazebo_scenarios import static_grid
        from feedback_agent.planning.navigation import plan
        from feedback_agent.planning.geometry import digest
        grid=static_grid('route-obstacle');before=deepcopy(grid);vehicle=make_case('open',11)['vehicle']
        result=plan(grid,vehicle,[0.,0.,0.],[8.,3.],dict(global_planner='clearance_astar',local_planner='guided_hybrid_astar'))
        self.assertEqual(result['status'],'found',result['reason'])
        self.assertEqual(grid,before)
        self.assertEqual(result['map_sha256'],digest(grid))
        self.assertNotEqual(result['global_plan']['map_sha256'],digest(grid))
        self.assertEqual(result['runtime_validation']['status'],'valid')
        self.assertLessEqual(path_metrics(result['local_plan']['poses'],result['global_plan']['poses'])['guide_max_m'],.75)

    def test_snapshot_replay_and_overwrite_protection(self):
        with TemporaryDirectory() as directory:
            output = Path(directory)/'matrix'
            result = run_matrix(output, ['open', 'blocked'], [11], repeats=1,
                                selections=[dict(global_planner='astar', local_planner='hybrid_astar', decision='static_detour')])
            self.assertEqual(len(result['runs']), 2)
            self.assertEqual(result['runs'][0]['status'], 'found')
            self.assertEqual(result['runs'][1]['status'], 'not_found')
            snapshot = output/result['runs'][0]['input_file']
            import hashlib,json
            import feedback_agent.planning.navigation as navigation
            manifest=json.loads((output/'manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['source_sha256']['navigation.py'],hashlib.sha256(Path(navigation.__file__).read_bytes()).hexdigest())
            again = replay(snapshot)
            self.assertEqual(again['input_sha256'], result['runs'][0]['input_sha256'])
            self.assertEqual(again['status'], 'found')
            with self.assertRaises(FileExistsError):
                run_matrix(output, ['open'], [11])


if __name__ == '__main__': unittest.main()
