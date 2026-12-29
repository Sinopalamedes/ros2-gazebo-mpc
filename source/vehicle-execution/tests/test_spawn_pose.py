import importlib.util
from pathlib import Path
import unittest
import json
import subprocess
import sys
from tempfile import TemporaryDirectory

spec=importlib.util.spec_from_file_location('spawn_world',Path(__file__).resolve().parents[1]/'scripts/generate_world.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class SpawnPoseTests(unittest.TestCase):
    def test_position_and_yaw_are_explicit_and_bounded(self):
        self.assertEqual(module.validate_spawn_pose([2.,-1.,.7]),[2.,-1.,.7])
        for value in ([float('nan'),0,0],[1000,0,0],[0,0,4],[0,0],[True,0,0]):
            with self.subTest(value=value),self.assertRaises(ValueError):module.validate_spawn_pose(value)

    def test_cli_emits_position_and_quaternion_without_changing_world_geometry(self):
        with TemporaryDirectory() as root:
            out=Path(root)/'world.sdf'
            subprocess.run([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/generate_world.py'),
                            '--output',str(out),'--spawn-pose','1.5','-.5','.3'],check=True,capture_output=True)
            self.assertEqual(json.loads((out.parent/'spawn-pose.json').read_text()),[1.5,-.5,.3])
            self.assertEqual((out.parent/'spawn-position.txt').read_text(),'x: 1.5, y: -0.5')
            self.assertIn('orientation:',(out.parent/'spawn-orientation.txt').read_text())
            self.assertIn('vehicle_execution',out.read_text())
