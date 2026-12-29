import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.planning.road_scene import scene,verify_world,checkpoints
from feedback_agent.demo.runtime import Runtime
from tests.test_road_scene import network


class RoadExecutionTests(unittest.TestCase):
    def test_route_anchors_are_generated_from_route_length(self):
        self.assertEqual(checkpoints([[0,0],[20,0],[20,10]]),[[12.,0.],[20.,4.],[20,10]])

    def test_provider_generated_world_matches_and_tampered_obstacle_rejects(self):
        p1=Path(__file__).resolve().parents[2]/'vehicle-execution/scripts/generate_world.py'
        spec=importlib.util.spec_from_file_location('p1_world',p1);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        bundle=scene(network(),[102,200,0],[118,200],obstacles=[dict(center_xy_m=[108,200],size_xyz_m=[1,1,1])])
        with TemporaryDirectory() as root:
            p=Path(root)/'world.sdf';p.write_text(module.build(road_scene=bundle))
            self.assertEqual(verify_world(bundle,p,.001)['status'],'verified')
            p.write_text(p.read_text().replace('6 0 0.5 0 0 0','7 0 0.5 0 0 0'))
            with self.assertRaisesRegex(ValueError,'POSE_MISMATCH'):verify_world(bundle,p,.001)

    def test_legacy_named_targets_cannot_run_in_road_scene(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                runtime.world='karlsruhe-road'
                with self.assertRaisesRegex(ValueError,'USE_NAVIGATION'):runtime.command('start',dict(targets=['A']))
            finally:runtime.close()


if __name__=='__main__':unittest.main()
