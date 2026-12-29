import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.demo.lab_gazebo import physical_case
from feedback_agent.planning.road_scene import verify_world
from feedback_agent.planning.geometry import digest

ROOT=Path(__file__).resolve().parents[1]


class LabGazeboTests(unittest.TestCase):
    def test_physical_default_matches_console_not_experimental_selection(self):
        case=physical_case('open',11)
        self.assertEqual(case['navigation_selection']['global_planner'],'astar')
        self.assertEqual(case['navigation_selection']['local_planner'],'hybrid_astar')

    def test_explicit_speed_is_frozen_and_invalid_values_rejected(self):
        case=physical_case('obstacle',29,speed_mps=.35)
        self.assertEqual(case['desired_speed_mps'],.35)
        for value in (0,True,1.1):
            with self.assertRaises(ValueError):physical_case('open',11,speed_mps=value)

    def test_snapshot_loads_frozen_geometry_and_rejects_path_or_hash_tampering(self):
        from feedback_agent.demo.lab_gazebo import load_snapshot
        with TemporaryDirectory() as directory:
            p=Path(directory)/'snapshot.json';case=physical_case('obstacle',11)
            p.write_text(json.dumps(dict(cases=[case],repeats=2)),encoding='utf-8')
            self.assertEqual(load_snapshot(p),[case])
            case['id']='../escape';p.write_text(json.dumps(dict(cases=[case])),encoding='utf-8')
            with self.assertRaises(ValueError):load_snapshot(p)
            case=physical_case('obstacle',11);case['road_scene_bundle']['goal_xy_m'][0]+=.1
            p.write_text(json.dumps(dict(cases=[case])),encoding='utf-8')
            with self.assertRaises(ValueError):load_snapshot(p)
    def test_existing_road_scene_identity_excludes_runtime_elapsed(self):
        from feedback_agent.demo.road_scenarios import load_road_scene
        a=load_road_scene(ROOT/'examples/maps','karlsruhe-road-obstacle')
        b=load_road_scene(ROOT/'examples/maps','karlsruhe-road-obstacle')
        self.assertEqual(a['scene_sha256'],b['scene_sha256'])
        self.assertNotIn('elapsed_s',a['global_plan'])

    def test_seed_freezes_geometry_and_normalized_start(self):
        a=physical_case('obstacle',11);b=physical_case('obstacle',11);c=physical_case('obstacle',29)
        self.assertEqual(a,b)
        self.assertNotEqual(a['road_scene_bundle']['obstacles'],c['road_scene_bundle']['obstacles'])
        self.assertEqual(a['road_scene_bundle']['start_pose'][:2],[0.,0.])
        self.assertEqual(a['goal_xy_m'],a['road_scene_bundle']['goal_xy_m'])
        checked=dict(a['road_scene_bundle']);signature=checked.pop('scene_sha256')
        self.assertEqual(signature,digest(checked))

    def test_actual_p1_generator_and_independent_world_check_agree(self):
        spec=importlib.util.spec_from_file_location('p1_lab_world',ROOT.parent/'vehicle-execution/scripts/generate_world.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with TemporaryDirectory() as directory:
            p=Path(directory);case=physical_case('obstacle',11);bundle=case['road_scene_bundle']
            (p/'scene.json').write_text(json.dumps(bundle),encoding='utf-8')
            accepted=module.load_road_scene(p/'scene.json')
            (p/'world.sdf').write_text(module.build(road_scene=accepted),encoding='utf-8')
            self.assertEqual(verify_world(bundle,p/'world.sdf',.001)['status'],'verified')
            changed=(p/'world.sdf').read_text().replace('road_obstacle_0','unknown_box')
            (p/'world.sdf').write_text(changed)
            with self.assertRaises(ValueError):verify_world(bundle,p/'world.sdf',.001)


if __name__=='__main__':unittest.main()
