from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from vehicle_execution.control import Config


class DescriptionTests(unittest.TestCase):
    def test_urdf_tree_inertia_and_control_geometry(self):
        root = ET.parse(Path(__file__).resolve().parents[1] / 'description/vehicle.urdf').getroot()
        self.assertEqual(root.tag, 'robot')
        links = {link.attrib['name']: link for link in root.findall('link')}
        children = []
        parents = {}
        joints = {joint.attrib['name']: joint for joint in root.findall('joint')}
        for joint in joints.values():
            parent = joint.find('parent').attrib['link']
            child = joint.find('child').attrib['link']
            self.assertIn(parent, links)
            self.assertIn(child, links)
            children.append(child)
            parents[child] = parent
        self.assertEqual(len(children), len(set(children)))
        self.assertEqual(set(links) - set(children), {'chassis'})
        for name, link in links.items():
            seen = set()
            current = name
            while current in parents:
                self.assertNotIn(current, seen)
                seen.add(current)
                current = parents[current]
            self.assertEqual(current, 'chassis')
            self.assertGreater(float(link.find('inertial/mass').attrib['value']), 0)
            tensor = link.find('inertial/inertia').attrib
            diagonal = [float(tensor[a]) for a in ('ixx', 'iyy', 'izz')]
            self.assertTrue(all(v > 0 for v in diagonal))
            self.assertLessEqual(max(diagonal), sum(diagonal) - max(diagonal))
        cfg = Config()
        for side, y in [('left', 0.4), ('right', -0.4)]:
            position = [float(v) for v in joints[f'front_{side}_steer'].find('origin').attrib['xyz'].split()]
            self.assertEqual(position, [cfg.wheelbase, y, 0])
            self.assertEqual(joints[f'rear_{side}_wheel'].attrib['type'], 'continuous')
        plugin = root.find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
        for tag in ('left_joint', 'right_joint', 'left_steering_joint', 'right_steering_joint'):
            self.assertIn(plugin.findtext(tag), joints)
        self.assertEqual(float(plugin.findtext('wheel_base')), cfg.wheelbase)
        self.assertEqual(float(plugin.findtext('steering_limit')), cfg.max_steer)
        self.assertEqual(float(plugin.findtext('min_velocity')), -cfg.max_speed)
