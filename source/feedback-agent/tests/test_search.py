"""Search behavior, geometry rejection and bounded termination."""
from copy import deepcopy
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from feedback_agent.demo.joint import scenario, geometry_from_urdf, metrics, P1_SOURCE
from feedback_agent.planning.geometry import validate_candidate
from feedback_agent.planning.search import search, connector


def vehicle():
    return dict(schema_version='p2-vehicle-geometry-0.1',profile_id='test',revision='1',
                frame_id='world',reference_point='rear_axle',front_m=1.21,rear_m=.21,half_width_m=.61,
                tracking_margin_m=.25,minimum_turning_radius_m=2.5,source='synthetic test fixture')


class SearchTests(unittest.TestCase):
    def test_model_drift_requires_review(self):
        source=P1_SOURCE.parent/'description/vehicle.urdf'
        config=SimpleNamespace(wheelbase=1.,max_steer=.5)
        self.assertEqual(geometry_from_urdf(source,config)['half_width_m'],.61)
        with TemporaryDirectory() as directory:
            changed=Path(directory)/'vehicle.urdf'
            changed.write_text(source.read_text(encoding='utf-8').replace('radius="0.2"','radius="0.3"'),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'URDF_GEOMETRY_REVIEW_REQUIRED'):
                geometry_from_urdf(changed,config)

    def test_tracking_metric_detects_clearance_failure(self):
        rows=[dict(sim_time_s=float(i),vehicle_state=dict(x_m=float(i),y_m=0.,yaw_rad=0.)) for i in range(2)]
        grid=scenario('curve');grid['cells'][20][12]=1
        result=metrics(rows,[[0.,0.,0.],[2.,0.,0.]],grid,vehicle())
        self.assertEqual(result['tracking_rms_m'],0.)
        self.assertEqual(result['footprint_replay'],'COLLISION')

    def test_curve_is_generated_and_independently_validated(self):
        grid=scenario('curve');v=vehicle()
        result=search(grid,v,[0.,0.,0.],[8.,3.])
        self.assertEqual(result['status'],'found',result)
        self.assertFalse(result['execution_authorized'])
        self.assertEqual(result['poses'][-1][:2],[8.,3.])
        self.assertGreater(max(abs(p[2]) for p in result['poses']),.1)
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=v,
            start_pose=[0.,0.,0.],goal_xy_m=[8.,3.],poses=result['poses']))
        self.assertEqual(checked['status'],'valid',checked)

    def test_clear_long_arc_avoids_unnecessary_curvature_switches(self):
        result=search(scenario('curve'),vehicle(),[0.,0.,0.],[8.,3.])
        self.assertEqual(result['expanded'],1)
        poses=result['poses']
        # The circle through the goal tangent to the start has curvature 6/73.
        curvature=6/73
        for a,b in zip(poses,poses[1:]):
            self.assertAlmostEqual((b[2]-a[2])/math.dist(a[:2],b[:2]),curvature,places=5)
        self.assertIsNone(connector([0,0,0],[1e6,1],2.5,maximum_distance=20.))

    def test_direct_arc_mirror_is_equally_valid(self):
        result=search(scenario('curve'),vehicle(),[0.,0.,0.],[8.,-3.])
        self.assertEqual(result['status'],'found')
        self.assertEqual(result['expanded'],1)
        self.assertLess(result['poses'][-1][2],0)

    def test_obstacle_requires_a_different_route(self):
        grid=scenario('obstacle');v=vehicle()
        original=search(scenario('curve'),v,[0.,0.,0.],[8.,3.])
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=v,
            start_pose=[0.,0.,0.],goal_xy_m=[8.,3.],poses=original['poses']))
        self.assertEqual(checked['status'],'rejected')
        result=search(grid,v,[0.,0.,0.],[8.,3.])
        self.assertEqual(result['status'],'found',result)
        self.assertGreater(result['expanded'],1)
        self.assertEqual(result['validation']['status'],'valid')

    def test_tight_original_fixture_has_no_candidate(self):
        result=search(scenario('tight'),vehicle(),[0.,0.,0.],[8.,3.])
        self.assertEqual(result['status'],'not_found')
        self.assertEqual(result['reason'],'SEARCH_EXHAUSTED')

    def test_blocked_map_does_not_claim_proven_infeasibility(self):
        result=search(scenario('blocked'),vehicle(),[0.,0.,0.],[8.,3.],max_expansions=8)
        self.assertEqual(result['status'],'not_found')
        self.assertIn(result['reason'],('EXPANSION_LIMIT','SEARCH_EXHAUSTED','SEARCH_BUDGET_EXCEEDED'))
        self.assertEqual(result['poses'],[])

    def test_invalid_start_and_unknown_are_rejected(self):
        for value in (1,-1):
            grid=scenario('curve');grid['cells'][20][12]=value
            result=search(grid,vehicle(),[0.,0.,0.],[8.,3.])
            self.assertEqual(result['status'],'not_found')
            self.assertTrue(result['reason'].startswith('INVALID_START_'))

    def test_invalid_budget_goal_and_no_input_mutation(self):
        grid=scenario('curve');before=deepcopy(grid)
        for kwargs in ({'seconds':float('nan')},{'seconds':11},{'max_expansions':True},{'max_expansions':0}):
            with self.assertRaises(ValueError):search(grid,vehicle(),[0.,0.,0.],[8.,3.],**kwargs)
        with self.assertRaises(ValueError):search(grid,vehicle(),[0.,0.,0.],[math.inf,3.])
        result=search(grid,vehicle(),[0.,0.,0.],[8.,3.],seconds=1e-9)
        self.assertEqual(result['reason'],'SEARCH_BUDGET_EXCEEDED')
        self.assertEqual(grid,before)


if __name__=='__main__':
    unittest.main()
