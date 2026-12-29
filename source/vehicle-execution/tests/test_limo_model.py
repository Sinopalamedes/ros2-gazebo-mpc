from pathlib import Path
import importlib.util
import json
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from limo_model import configure_limo, PARAMETERS


class LimoModelTests(unittest.TestCase):
    @unittest.skipUnless(importlib.util.find_spec('xacro'),'Requires ROS Xacro')
    def test_expanded_model_has_explicit_bounded_low_speed_action_budget(self):
        with TemporaryDirectory() as directory:
            result=subprocess.run([sys.executable,str(ROOT/'scripts/expand_description.py'),
                '--vehicle-model','limo','--output-dir',directory],capture_output=True,text=True,timeout=20)
            self.assertEqual(result.returncode,0,result.stderr)
            config=json.loads((Path(directory)/'control-config.json').read_text())
            profile=json.loads((Path(directory)/'model-profile.json').read_text())
            self.assertEqual(config['timeout'],120.)
            self.assertEqual(profile['action_timeout_sim_s'],config['timeout'])

    def model(self):
        return ET.parse(ROOT / 'description/vehicle.urdf').getroot()

    def test_assets_geometry_and_positive_inertia(self):
        robot = self.model()
        configure_limo(robot, ROOT / 'description/limo/meshes')
        self.assertEqual(robot.get('name'), 'limo')
        self.assertEqual(PARAMETERS['wheelbase'], '0.2')
        self.assertEqual(PARAMETERS['track'], '0.14')
        meshes = robot.findall('.//visual/geometry/mesh')
        self.assertEqual(len(meshes), 5)
        self.assertTrue(all(Path(mesh.get('filename')).is_file() for mesh in meshes))
        mass = sum(float(link.find('inertial/mass').get('value')) for link in robot.findall('link'))
        self.assertAlmostEqual(mass, 4.8)
        for inertia in robot.findall('.//inertia'):
            values = [float(inertia.get(axis)) for axis in ('ixx', 'iyy', 'izz')]
            self.assertTrue(all(value > 0 for value in values))
            self.assertLessEqual(max(values), sum(values) / 2 + 1e-9)

    def test_missing_mesh_fails_before_launch(self):
        with self.assertRaises(FileNotFoundError):
            configure_limo(self.model(), ROOT / 'description/missing-assets')
