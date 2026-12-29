import copy
import math
import unittest

from feedback_agent.planning.road_environment import build_environment, route_context


def network():
    nodes = {'s': [100, 200], 'a': [110, 200], 'g': [120, 200],
             'b': [110, 208], 'h': [120, 208]}
    edges = [('sa', 's', 'a'), ('ag', 'a', 'g'), ('ab', 'a', 'b'), ('bh', 'b', 'h')]
    lanes = []
    result = []
    for name, u, v in edges:
        a, b = nodes[u], nodes[v]
        length = math.dist(a, b)
        normal = [-(b[1]-a[1])/length, (b[0]-a[0])/length]
        lanes.append(dict(id=name, left=[[p[k]+normal[k] for k in (0, 1)] for p in (a, b)],
                          right=[[p[k]-normal[k] for k in (0, 1)] for p in (a, b)]))
        result.append(dict(id=name, u=u, v=v, cost_m=length, geometry=[a, b]))
    return dict(frame_id='map_local', nodes=nodes, edges=result, lanes=lanes)


class FixedRoadEnvironmentTests(unittest.TestCase):
    def test_queries_keep_fixed_environment_and_unselected_roads(self):
        source = network()
        original = copy.deepcopy(source)
        env = build_environment(source, origin_xy_m=[100, 200])
        frozen = copy.deepcopy(env)
        first = route_context(env, [2, 0, 0], [18, 0])
        other = route_context(env, [3, 0, 0], [18, 8], algorithm='dijkstra')
        self.assertEqual(first['global_plan']['status'], 'found')
        self.assertEqual(other['global_plan']['edges'], ['sa', 'ab', 'bh'])
        self.assertEqual(first['environment_sha256'], other['environment_sha256'])
        self.assertNotEqual(first['route_sha256'], other['route_sha256'])
        self.assertEqual(first['start_pose'], [2, 0, 0])
        self.assertEqual({x['id'] for x in env['lanes']}, {'sa', 'ag', 'ab', 'bh'})
        grid = env['grid']; x, y = 15, 8
        ix = math.floor((x-grid['origin_xy_m'][0])/grid['resolution_m'])
        iy = math.floor((y-grid['origin_xy_m'][1])/grid['resolution_m'])
        self.assertEqual(grid['cells'][iy][ix], 0)
        self.assertEqual(source, original)
        self.assertEqual(env, frozen)
        self.assertFalse(first['execution_authorized'])

    def test_identity_is_repeatable_and_geometry_sensitive(self):
        a = build_environment(network(), origin_xy_m=[100, 200])
        b = build_environment(network(), origin_xy_m=[100, 200])
        self.assertEqual(a, b)
        q = route_context(a, [2, 0, 0], [18, 0])
        self.assertEqual(q['route_sha256'], route_context(a, [2, 0, 0], [18, 0])['route_sha256'])
        box = dict(center_xy_m=[115, 200], size_xyz_m=[1, 1, 1])
        c = build_environment(network(), origin_xy_m=[100, 200], obstacles=[box])
        self.assertNotEqual(a['environment_sha256'], c['environment_sha256'])
        self.assertEqual(c['obstacles'][0]['center_xy_m'], [15, 0])

    def test_bad_endpoints_and_closures_fail_without_mutating_environment(self):
        env = build_environment(network(), origin_xy_m=[100, 200])
        original = copy.deepcopy(env)
        self.assertEqual(route_context(env, [2, 0, 0], [18, 0], closed_lanes=['ag'])['global_plan']['status'], 'not_found')
        self.assertEqual(route_context(env, [2, 0, 0], [100, 100])['global_plan']['reason'], 'ENDPOINT_NOT_DRIVABLE')
        with self.assertRaisesRegex(ValueError, 'CLOSED_LANE'):
            route_context(env, [2, 0, 0], [18, 0], closed_lanes=['unknown'])
        with self.assertRaises(ValueError):
            route_context(env, [2, 0, float('nan')], [18, 0])
        self.assertEqual(env, original)

    def test_obstacle_endpoint_and_modified_environment_are_rejected(self):
        env = build_environment(network(), origin_xy_m=[100, 200],
            obstacles=[dict(center_xy_m=[102, 200], size_xyz_m=[1, 1, 1])])
        self.assertEqual(route_context(env, [2, 0, 0], [18, 0])['global_plan']['reason'], 'ENDPOINT_NOT_DRIVABLE')
        env['network']['nodes']['s'][0] += .1
        with self.assertRaisesRegex(ValueError, 'ENVIRONMENT_IDENTITY'):
            route_context(env, [2, 0, 0], [18, 0])

    def test_invalid_map_and_grid_budget_rejected(self):
        with self.assertRaises(ValueError):
            build_environment(network(), origin_xy_m=[float('nan'), 0])
        bad = network(); bad['lanes'][0]['id'] = 'unknown'
        with self.assertRaises(ValueError):
            build_environment(bad, origin_xy_m=[100, 200])
        with self.assertRaisesRegex(ValueError, 'GRID_LIMIT'):
            build_environment(network(), origin_xy_m=[100, 200], resolution=.1, max_cells=10)


if __name__ == '__main__':
    unittest.main()
