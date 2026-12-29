import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from feedback_agent.demo.joint import scenario, geometry_from_urdf, P1_SOURCE
from feedback_agent.demo.runtime import Runtime
from feedback_agent.planning.geometry import validate_candidate
from feedback_agent.planning.geometry import digest
from feedback_agent.planning.navigation import plan, options
from feedback_agent.planning.lanelet_preview import local_preview
from feedback_agent.planning.road_network import osm_network, lanelet_network, route, grid_network


class NavigationTests(unittest.TestCase):
    def vehicle(self):
        return geometry_from_urdf(P1_SOURCE.parent/'description/vehicle.urdf',SimpleNamespace(wheelbase=1.,max_steer=.5))

    def test_astar_and_dijkstra_same_directed_shortest_cost(self):
        graph=dict(nodes={'s':[0,0],'a':[2,0],'b':[0,3],'g':[4,0]},edges=[
            dict(id='sa',u='s',v='a',cost_m=2),dict(id='ag',u='a',v='g',cost_m=2),
            dict(id='sb',u='s',v='b',cost_m=3),dict(id='bg',u='b',v='g',cost_m=5)])
        for algorithm in ('astar','dijkstra'):
            result=route(graph,[0,0],[4,0],algorithm=algorithm)
            self.assertEqual(result['edges'],['sa','ag']);self.assertEqual(result['length_m'],4)
            self.assertEqual(route(graph,[4,0],[0,0],algorithm=algorithm)['status'],'not_found')
            self.assertEqual(route(graph,[0,0],[4,0],algorithm=algorithm,blocked=['ag'])['length_m'],8)

    def test_bad_cost_and_remote_endpoints_rejected(self):
        graph=dict(nodes={'s':[0,0],'g':[4,0]},edges=[dict(id='x',u='s',v='g',cost_m=1)])
        with self.assertRaisesRegex(ValueError,'EDGE_COST'):route(graph,[0,0],[4,0])
        graph['edges'][0]['cost_m']=4
        self.assertEqual(route(graph,[100,100],[4,0])['reason'],'ENDPOINT_TOO_FAR_FROM_ROAD')
        with self.assertRaises(ValueError):route(graph,[float('nan'),0],[0,0])

    def test_interior_projection_keeps_oneway_direction(self):
        graph=dict(nodes={'s':[0,0],'g':[10,0]},edges=[dict(id='x',u='s',v='g',cost_m=10)])
        result=route(graph,[2,1],[8,1],edge_snap=True)
        self.assertAlmostEqual(result['length_m'],6)
        self.assertEqual(result['snap_distance_m'],[1,1])
        self.assertEqual(result['poses'][0],[2,0])
        self.assertEqual(route(graph,[8,1],[2,1],edge_snap=True)['status'],'not_found')

    def test_grid_never_cuts_diagonal_occupied_corner(self):
        graph=grid_network(dict(cells=[[0,1],[1,0]],resolution_m=1,origin_xy_m=[0,0]))
        self.assertEqual(graph['edges'],[])

    def test_osm_oneway_reverse_and_private_access(self):
        xml='''<osm><node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="0.0001"/>
        <node id="3" lat="0" lon="0.0002"/><way id="9"><nd ref="1"/><nd ref="2"/>
        <tag k="highway" v="residential"/><tag k="oneway" v="-1"/></way>
        <way id="10"><nd ref="2"/><nd ref="3"/><tag k="highway" v="service"/><tag k="access" v="private"/></way></osm>'''
        with TemporaryDirectory() as directory:
            p=Path(directory)/'test.osm';p.write_text(xml)
            graph=osm_network(p,[-1,-1,1,1])
            self.assertEqual([(e['u'],e['v']) for e in graph['edges']],[('2','1')])

    def test_each_local_algorithm_returns_independently_valid_path(self):
        grid=scenario('curve');vehicle=self.vehicle()
        for global_algorithm in ('astar','dijkstra'):
            for local in ('hybrid_astar','quintic_reference'):
                result=plan(grid,vehicle,[0.,0.,0.],[8.,3.],dict(global_planner=global_algorithm,local_planner=local))
                self.assertEqual(result['status'],'found',result['reason'])
                self.assertEqual(result['selection']['local_planner'],local)
                check=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
                    start_pose=[0.,0.,0.],goal_xy_m=[8.,3.],poses=result['local_plan']['poses']))
                self.assertEqual(check['status'],'valid')

    def test_osm_crossing_segment_survives_bbox_clipping(self):
        xml='''<osm><node id="1" lat="0" lon="-0.002"/><node id="2" lat="0" lon="0.002"/>
        <way id="9"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way></osm>'''
        with TemporaryDirectory() as directory:
            p=Path(directory)/'test.osm';p.write_text(xml)
            graph=osm_network(p,[-.001,-.001,.001,.001])
            self.assertEqual(len(graph['edges']),2)
            self.assertAlmostEqual(graph['edges'][0]['cost_m'],222.3898533,places=5)

    def test_policy_stop_differs_from_static_detour(self):
        grid=scenario('curve');res=grid['resolution_m'];ox,oy=grid['origin_xy_m']
        grid['cells'][int((1.-oy)/res)][int((4.-ox)/res)]=1
        result=plan(grid,self.vehicle(),[0.,0.,0.],[8.,2.],dict(decision='conservative_stop'))
        self.assertEqual(result['reason'],'POLICY_STOP_DIRECT_ROUTE_BLOCKED')
        self.assertIsNone(result['local_plan'])

    def test_unknown_algorithms_never_silently_fallback(self):
        with self.assertRaises(ValueError):options(dict(local_planner='apollo_em'))

    def test_city_preview_cannot_dispatch_to_gazebo(self):
        with TemporaryDirectory() as directory:
            runtime=Runtime(directory,headless=True)
            try:
                runtime.navigation=dict(plan_id='city',scope='munich',status='found')
                with self.assertRaisesRegex(ValueError,'NO_EXECUTABLE'):runtime.command('navigation_start',dict(plan_id='city'))
                self.assertTrue(runtime.jobs.empty())
            finally:runtime.close()

    def test_old_plan_rejected_after_vehicle_profile_or_start_changes(self):
        with TemporaryDirectory() as directory:
            runtime=Runtime(directory,headless=True)
            try:
                runtime.connected=True;runtime.info=dict(identity=dict(run_id='same'))
                runtime.config=dict(stop_speed=.01);runtime.inputs=dict(map=scenario('curve'),vehicle=self.vehicle())
                state=dict(x_m=0.,y_m=0.,yaw_rad=0.,speed_mps=0.)
                runtime.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=dict(vehicle_state=state)))
                runtime.navigation=dict(plan_id='checked',scope='runtime',status='found',identity=runtime.info['identity'],
                    start_pose=[0.,0.,0.],map_sha256=digest(runtime.inputs['map']),vehicle_sha256=digest(runtime.inputs['vehicle']))
                runtime.inputs['vehicle']['tracking_margin_m']+=.1
                with self.assertRaisesRegex(ValueError,'NAVIGATION_RUNTIME_CHANGED'):
                    runtime.command('navigation_start',dict(plan_id='checked'))
                self.assertTrue(runtime.jobs.empty())
                runtime.navigation['vehicle_sha256']=digest(runtime.inputs['vehicle']);state['x_m']=1.
                with self.assertRaisesRegex(ValueError,'NAVIGATION_START_CHANGED'):
                    runtime.command('navigation_start',dict(plan_id='checked'))
                self.assertTrue(runtime.jobs.empty())
            finally:
                runtime.monitor=None;runtime.close()

    def test_real_map_frozen_and_astar_dijkstra_agree(self):
        directory=Path(__file__).resolve().parents[1]/'examples/maps'
        source=json.loads((directory/'karlsruhe.source.json').read_text(encoding='utf-8'))
        graph=lanelet_network(directory/'karlsruhe.osm')
        edge=max(graph['edges'],key=lambda e:e['cost_m'])
        a,b=graph['nodes'][edge['u']],graph['nodes'][edge['v']]
        result=[route(graph,a,b,algorithm=name) for name in ('astar','dijkstra')]
        self.assertTrue(all(p['status']=='found' for p in result))
        self.assertAlmostEqual(result[0]['length_m'],result[1]['length_m'])
        self.assertFalse(graph['execution_authorized'])

    def test_real_lane_corridor_preview_and_algorithm_rejection(self):
        directory=Path(__file__).resolve().parents[1]/'examples/maps'
        example=json.loads((directory/'karlsruhe-route.json').read_text(encoding='utf-8'))
        graph=lanelet_network(directory/'karlsruhe.osm')
        global_plan=route(graph,example['start'][:2],example['goal'],edge_snap=True)
        hybrid=local_preview(graph,global_plan,self.vehicle(),example['start'][2],dict(local_planner='hybrid_astar'))
        self.assertEqual(hybrid['status'],'found',hybrid['reason'])
        self.assertFalse(hybrid['execution_authorized'])
        quintic=local_preview(graph,global_plan,self.vehicle(),example['start'][2],dict(local_planner='quintic_reference'))
        self.assertEqual(quintic['status'],'not_found')
        self.assertEqual(quintic['reason'],'QUINTIC_NO_VALID_CANDIDATE')
