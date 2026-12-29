import json
import math
from pathlib import Path
import unittest
from feedback_agent.demo.road_scenarios import load_road_scene
from feedback_agent.planning.road_scene import plan_road


class RoadReferenceTests(unittest.TestCase):
    def test_replanning_from_progress_does_not_include_road_behind_vehicle(self):
        from feedback_agent.planning.road_reference import guide_candidate
        maps=Path(__file__).resolve().parents[1]/'examples/maps'
        vehicle=json.loads((maps/'preview-vehicle.json').read_text())
        grid=dict(schema_version='p2-grid-0.1',map_id='straight-road',revision='1',frame_id='world',
                  resolution_m=.25,origin_xy_m=[-2.,-4.],cells=[[0]*80 for _ in range(32)])
        result=guide_candidate(grid,vehicle,[10.,0.,0.],[16.,0.],[[float(i),0.] for i in range(20)])
        self.assertEqual(result['status'],'found')
        self.assertTrue(all(point[0]>=10.-1e-8 for point in result['poses']))

    def test_road_time_budget_scales_with_length_but_is_bounded(self):
        from feedback_agent.planning.road_reference import mission_seconds
        self.assertEqual(mission_seconds(None),90)
        n=dict(road_scene_sha256='test',global_plan=dict(poses=[[0,0],[18,0]]),desired_speed_mps=.35)
        self.assertEqual(mission_seconds(n),133)
        n['global_plan']['poses'][-1]=[1000,0]
        self.assertEqual(mission_seconds(n),180)
        n['global_plan']['poses'][-1]=[8,0];n['obstacle_approach']=True
        self.assertGreater(mission_seconds(n),180)
        self.assertLessEqual(mission_seconds(n),600)

    def test_clear_and_obstacle_reference_follow_guide_with_terminal_tangent(self):
        maps=Path(__file__).resolve().parents[1]/'examples/maps'
        vehicle=json.loads((maps/'preview-vehicle.json').read_text(encoding='utf-8'))
        for case in ('karlsruhe-road','karlsruhe-road-obstacle'):
            with self.subTest(case=case):
                b=load_road_scene(maps,case)
                p=plan_road(b,vehicle,b['start_pose'],b['goal_xy_m'],{})
                local=p['local_plan']
                self.assertEqual(local['status'],'found')
                self.assertEqual(local['algorithm'],'road-guide-cubic-hermite')
                self.assertTrue(local['goal_yaw_constrained'])
                self.assertLess(abs(math.remainder(local['poses'][-1][2]-local['goal_yaw_rad'],2*math.pi)),1e-8)
                self.assertEqual(local['validation']['status'],'valid')
                def distance(point,a,b):
                    dx,dy=b[0]-a[0],b[1]-a[1];n=dx*dx+dy*dy
                    t=max(0.,min(1.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/n)) if n else 0.
                    return math.hypot(point[0]-a[0]-t*dx,point[1]-a[1]-t*dy)
                guide=p['global_plan']['poses']
                deviation=max(min(distance(point,a,b) for a,b in zip(guide,guide[1:])) for point in local['poses'])
                # This fixed road fixture previously deviated by 0.563m.
                self.assertLess(deviation,.5)
                if case=='karlsruhe-road':self.assertEqual(local['road_offset_m'],0.)


if __name__=='__main__':unittest.main()
