import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.demo.road_scenarios import load_road_scene
from feedback_agent.planning.road_scene import plan_road,verify_world
from feedback_agent.planning.geometry import validate_candidate
import json
from types import SimpleNamespace
from feedback_agent.demo.runtime import Runtime


class StaticAvoidanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root=Path(__file__).resolve().parents[1];maps=cls.root/'examples/maps'
        cls.vehicle=json.loads((maps/'preview-vehicle.json').read_text(encoding='utf-8'))
        cls.detour=load_road_scene(maps,'karlsruhe-road-obstacle')
        cls.blocked=load_road_scene(maps,'karlsruhe-road-blocked')

    def test_nominal_conflict_produces_valid_in_road_detour(self):
        b=self.detour;p=plan_road(b,self.vehicle,b['start_pose'],b['goal_xy_m'],{})
        self.assertEqual(p['avoidance']['nominal_check']['reason'],'COLLISION')
        self.assertEqual(p['avoidance']['selected'],'DETOUR_STATIC_OBSTACLE')
        self.assertEqual(p['status'],'found')
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=b['local_grid'],vehicle=self.vehicle,
            start_pose=b['start_pose'],goal_xy_m=p['local_goal_xy_m'],poses=p['local_plan']['poses']))
        self.assertEqual(checked['status'],'valid')

    def test_same_box_with_conservative_policy_stops_without_candidate(self):
        b=self.detour;p=plan_road(b,self.vehicle,b['start_pose'],b['goal_xy_m'],dict(decision='conservative_stop'))
        self.assertEqual(p['avoidance']['selected'],'STOP_BLOCKED_NOMINAL')
        self.assertEqual(p['status'],'not_found');self.assertEqual(p['local_plan']['poses'],[])

    def test_full_block_never_permits_leaving_road(self):
        b=self.blocked;p=plan_road(b,self.vehicle,b['start_pose'],b['goal_xy_m'],{})
        self.assertEqual(p['global_plan']['status'],'found')
        self.assertEqual(p['avoidance']['selected'],'STOP_NO_VALID_LOCAL_PATH')
        self.assertEqual(p['status'],'not_found')

    def test_same_numeric_obstacle_is_generated_and_verified_in_p1_world(self):
        source=self.root.parent/'vehicle-execution/scripts/generate_world.py'
        spec=importlib.util.spec_from_file_location('static_world',source);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with TemporaryDirectory() as root:
            scene=Path(root)/'scene.json';scene.write_text(json.dumps(self.detour),encoding='utf-8')
            document=module.load_road_scene(scene)
            world=Path(root)/'world.sdf';world.write_text(module.build(road_scene=document),encoding='utf-8')
            self.assertEqual(verify_world(document,world,.001)['status'],'verified')

    def test_unknown_case_is_not_silently_replaced(self):
        with self.assertRaisesRegex(ValueError,'UNKNOWN_ROAD_SCENARIO'):
            load_road_scene(self.root/'examples/maps','invented-world')

    def test_static_obstacle_profile_uses_explicit_low_speed_without_tolerance_change(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                b=self.detour;runtime.connected=True;runtime.info=dict(identity=dict(run_id='r',episode_id='e'))
                runtime.config=dict(stop_speed=.05,max_speed=1.)
                obs=dict(observation_id='initial',vehicle_state=dict(x_m=0.,y_m=0.,yaw_rad=b['start_pose'][2],speed_mps=0.))
                runtime.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=obs))
                runtime.inputs=dict(map=b['local_grid'],vehicle=self.vehicle,road_scene=b)
                runtime.plan_navigation(dict(scope='runtime',use_current_start=True,goal=b['goal_xy_m'],selection={}))
                self.assertEqual(runtime.navigation['desired_speed_mps'],.35)
                self.assertEqual(runtime.config['stop_speed'],.05)
            finally:runtime.monitor=None;runtime.close()


if __name__=='__main__':unittest.main()
