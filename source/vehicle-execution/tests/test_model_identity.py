from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from model_identity import description_identity


class ModelIdentityTests(unittest.TestCase):
    def test_instance_comments_differ_but_joint_change_is_detected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path=Path(temporary)/'vehicle.urdf'
            path.write_text('<!-- generated from instance-A --><robot name="v"><joint name="steer" type="fixed"/></robot>')
            first=description_identity(path)
            path.write_text('<!-- generated from instance-B --><robot name="v"><joint name="steer" type="fixed"/></robot>')
            second=description_identity(path)
            self.assertNotEqual(first['raw_sha256'],second['raw_sha256'])
            self.assertEqual(first['structure_sha256'],second['structure_sha256'])
            path.write_text('<robot name="v"><joint name="steer" type="revolute"/></robot>')
            self.assertNotEqual(first['structure_sha256'],description_identity(path)['structure_sha256'])
