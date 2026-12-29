import math
import unittest
from xml.etree import ElementTree as ET

from feedback_agent.planning.geometry import Grid
from feedback_agent.planning.road_scene import scene, world_sdf


def network():
    return dict(frame_id='map_local',nodes={'s':[100,200],'g':[120,200]},
                edges=[dict(id='main',u='s',v='g',cost_m=20,geometry=[[100,200],[120,200]])],
                lanes=[dict(id='main',left=[[100,202],[120,202]],right=[[100,198],[120,198]])])


class RoadSceneTests(unittest.TestCase):
    def test_transform_preserves_route_length_heading_and_source(self):
        source=network();b=scene(source,[102,200,.2],[118,200])
        self.assertEqual(b['start_pose'],[0,0,.2]);self.assertEqual(b['goal_xy_m'],[16,0])
        self.assertAlmostEqual(b['global_plan']['length_m'],16)
        self.assertEqual(source['nodes']['s'],[100,200]);self.assertFalse(b['execution_authorized'])
        Grid.parse(b['local_grid'])

    def test_same_obstacle_geometry_blocks_grid_and_becomes_sdf_collision(self):
        b=scene(network(),[102,200,0],[118,200],obstacles=[dict(center_xy_m=[108,200],size_xyz_m=[1,1,1.5])])
        self.assertEqual(b['obstacles'][0]['center_xy_m'],[6,0])
        g=b['local_grid'];ox,oy=g['origin_xy_m'];r=g['resolution_m']
        def cell(x,y):return g['cells'][math.floor((y-oy)/r)][math.floor((x-ox)/r)]
        self.assertEqual(cell(6,0),1);self.assertEqual(cell(3,0),0);self.assertEqual(cell(3,2.5),1)
        model=ET.fromstring(world_sdf(b)).find("world/model[@name='static_obstacle_0']")
        self.assertEqual(model.find('pose').text,'6 0 0.75 0 0 0')
        self.assertEqual(model.find('link/collision/geometry/box/size').text,'1 1 1.5')

    def test_closed_road_blocks_global_and_unknown_closure_rejected(self):
        b=scene(network(),[102,200,0],[118,200],closed_lanes=['main'])
        self.assertEqual(b['global_plan']['status'],'not_found');self.assertNotIn('local_grid',b)
        with self.assertRaisesRegex(ValueError,'CLOSED_LANE'):
            scene(network(),[102,200,0],[118,200],closed_lanes=['invented'])

    def test_invalid_observation_and_budgets_fail_closed(self):
        with self.assertRaises(ValueError):scene(network(),[102,200,float('nan')],[118,200])
        with self.assertRaises(ValueError):scene(network(),[102,200,0],[118,200],resolution=.01)
        with self.assertRaises(ValueError):scene(network(),[102,200,0],[118,200],obstacles=[dict(center_xy_m=[108,200],size_xyz_m=[-1,1,1])])

    def test_lane_adjacent_to_route_not_automatically_drivable(self):
        n=network();n['lanes'].append(dict(id='unapproved-neighbor',left=[[100,206],[120,206]],right=[[100,202],[120,202]]))
        b=scene(n,[102,200,0],[118,200]);self.assertEqual([x['id'] for x in b['route_lanes']],['main'])


if __name__=='__main__':unittest.main()
