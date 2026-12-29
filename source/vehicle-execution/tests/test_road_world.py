import hashlib
import importlib.util
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET

spec=importlib.util.spec_from_file_location('road_world_generator',Path(__file__).resolve().parents[1]/'scripts/generate_world.py')
world=importlib.util.module_from_spec(spec);spec.loader.exec_module(world)


def bundle():
    value=dict(schema_version='p2-road-scene-0.1',start_pose=[0.,0.,1.1],network=dict(frame_id='world'),
               route_lanes=[dict(left=[[0,2],[10,2]],right=[[0,-2],[10,-2]])],
               obstacles=[dict(center_xy_m=[5,0],size_xyz_m=[1,1,1])])
    value['scene_sha256']=hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    return value


class RoadWorldTests(unittest.TestCase):
    def test_numeric_scene_generates_visual_lanes_and_colliding_obstacles(self):
        with TemporaryDirectory() as root:
            p=Path(root)/'scene.json';p.write_text(json.dumps(bundle()))
            doc=world.load_road_scene(p);self.assertEqual(doc['start_pose'][2],1.1)
            tree=ET.fromstring(world.build(road_scene=doc)).find('world')
            self.assertEqual(tree.get('name'),'vehicle_execution')
            self.assertEqual(len(tree.findall("model/link/collision")),2)
            self.assertEqual(tree.findtext("model[@name='road_obstacle_0']/link/pose"),'5 0 0.5 0 0 0')

    def test_changed_scene_hash_rejected(self):
        with TemporaryDirectory() as root:
            doc=bundle();doc['start_pose'][2]=0
            p=Path(root)/'scene.json';p.write_text(json.dumps(doc))
            with self.assertRaisesRegex(ValueError,'HASH_MISMATCH'):world.load_road_scene(p)

    def test_conflicting_world_layout_rejected_and_default_unchanged(self):
        with self.assertRaisesRegex(ValueError,'CONFLICT'):world.build(blocked=True,road_scene=bundle())
        tree=ET.fromstring(world.build()).find('world')
        self.assertEqual([m.get('name') for m in tree.findall('model')],['ground'])


if __name__=='__main__':unittest.main()
