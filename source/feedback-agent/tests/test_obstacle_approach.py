from copy import deepcopy
import unittest

from feedback_agent.planning.road_scene import scene, plan_road
from feedback_agent.planning.geometry import validate_candidate


class ObstacleApproachTests(unittest.TestCase):
    def setUp(self):
        network=dict(frame_id='map_local',nodes={'s':[100,200],'g':[120,200]},
                     edges=[dict(id='main',u='s',v='g',cost_m=20,geometry=[[100,200],[120,200]])],
                     lanes=[dict(id='main',left=[[100,202],[120,202]],right=[[100,198],[120,198]])])
        clear=scene(network,[102,200,0],[118,200])
        self.road=scene(network,[102,200,0],[118,200],
                        obstacles=[dict(center_xy_m=[108,200],size_xyz_m=[.6,5,1])])
        self.road['nominal_grid']=clear['local_grid']
        self.vehicle=dict(schema_version='p2-vehicle-geometry-0.1',profile_id='small-car',revision='1',
                          frame_id='world',reference_point='rear_axle',front_m=.261,rear_m=.061,
                          half_width_m=.121,tracking_margin_m=.05,minimum_turning_radius_m=.4,source='test small car')

    def test_blocked_road_has_collision_checked_approach_for_both_policies(self):
        for policy in ('static_detour','conservative_stop'):
            with self.subTest(policy=policy):
                plan=plan_road(self.road,self.vehicle,[0,0,0],[16,0],dict(decision=policy),approach=True)
                self.assertEqual(plan['status'],'found')
                self.assertEqual(plan['avoidance']['selected'],'APPROACH_OBSTACLE')
                self.assertTrue(plan['obstacle_approach'])
                self.assertLess(plan['local_goal_xy_m'][0],5.)
                self.assertGreater(plan['local_goal_xy_m'][0],.3)
                self.assertEqual(plan['waypoints'][0],plan['local_goal_xy_m'])
                checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=self.road['local_grid'],
                    vehicle=self.vehicle,start_pose=[0,0,0],goal_xy_m=plan['local_goal_xy_m'],poses=plan['local_plan']['poses']))
                self.assertEqual(checked['status'],'valid')

    def test_vehicle_already_at_obstacle_never_receives_unsafe_prefix(self):
        plan=plan_road(self.road,self.vehicle,[5.5,0,0],[16,0],{},approach=True)
        self.assertEqual(plan['status'],'not_found')

    def test_legacy_full_route_check_remains_blocked(self):
        plan=plan_road(self.road,self.vehicle,[0,0,0],[16,0],dict(decision='conservative_stop'))
        self.assertEqual(plan['status'],'not_found')

    def test_small_car_detour_can_start_at_the_approach_stop(self):
        from pathlib import Path
        from feedback_agent.demo.road_scenarios import load_road_scene
        road=load_road_scene(Path(__file__).resolve().parents[1]/'examples/maps',
                             'karlsruhe-road-obstacle',vehicle_profile='limo')
        approach=plan_road(road,self.vehicle,road['start_pose'],road['goal_xy_m'],{},approach=True)
        self.assertTrue(approach['obstacle_approach'])
        detour=plan_road(road,self.vehicle,approach['local_plan']['poses'][-1],approach['waypoints'][1],{})
        self.assertEqual(detour['status'],'found')
        self.assertNotEqual(detour['local_plan'].get('road_offset_m'),0.)
