import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET


@unittest.skipUnless(importlib.util.find_spec('xacro'),'xacro requires the ROS environment')
class StrictArrivalConfigTests(unittest.TestCase):
    def test_stricter_arrival_changes_config_but_not_vehicle_model(self):
        root=Path(__file__).resolve().parents[1]
        spec=importlib.util.spec_from_file_location('strict_description',root/'scripts/expand_description.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as directory:
            a,b=Path(directory)/'default',Path(directory)/'strict'
            default=module.expand({},a)
            strict=module.expand({},b,position_tolerance=.1)
            self.assertEqual(default.position_tolerance,.2)
            self.assertEqual(strict.position_tolerance,.1)
            # Xacro inserts source filenames into comments; those differ across
            # isolated temp directories. Compare every actual model element.
            self.assertEqual(ET.tostring(ET.parse(a/'vehicle.urdf').getroot()),
                             ET.tostring(ET.parse(b/'vehicle.urdf').getroot()))
            doc=json.loads((b/'control-config.json').read_text())
            self.assertEqual(doc['position_tolerance'],.1)
            self.assertEqual(doc['max_accel'],default.max_accel)

    def test_nonfinite_nonpositive_or_looser_radius_rejected_without_output(self):
        root=Path(__file__).resolve().parents[1]
        spec=importlib.util.spec_from_file_location('strict_description',root/'scripts/expand_description.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as directory:
            for value in (0,-.1,.201,float('inf'),float('nan'),True):
                target=Path(directory)/'invalid'
                with self.subTest(value=value),self.assertRaises(ValueError):module.expand({},target,value)
                self.assertFalse(target.exists())
