"""Fixed, bounded 2D road environment, independent of navigation queries.

Offline data foundation only: topology routes are not collision-certified vehicle
paths. Keeping all lane polygons does not grant permission to change lanes.
Legacy road_scene and the live console remain unchanged.
"""
from copy import deepcopy
import math

from .geometry import Grid, digest, finite
from .lanelet_preview import inside
from .road_network import route


def _point(value, size=2):
    return (isinstance(value, (list, tuple)) and len(value) == size
            and all(finite(v) and abs(v) <= 1e6 for v in value))


def build_environment(network, *, origin_xy_m, obstacles=(), resolution=.25, max_cells=50000):
    """Origin is a map configuration, never derived from start/goal. No I/O."""
    if (not isinstance(network, dict) or network.get('frame_id') != 'map_local'
            or not _point(origin_xy_m) or not finite(resolution) or not .1 <= resolution <= 1.
            or type(max_cells) is not int or not 1 <= max_cells <= 50000):
        raise ValueError('INVALID_FIXED_ENVIRONMENT')
    graph = deepcopy(network)
    nodes, edges, lanes = graph.get('nodes'), graph.get('edges'), graph.get('lanes')
    if (not isinstance(nodes, dict) or not nodes or len(nodes) > 20000
            or not isinstance(edges, list) or not edges or len(edges) > 60000
            or not isinstance(lanes, list) or not lanes or len(lanes) > 60000
            or any(not _point(p) for p in nodes.values())):
        raise ValueError('INVALID_FIXED_ROAD_NETWORK')
    ids = [e.get('id') for e in edges]
    if (any(not isinstance(i, str) or not i for i in ids) or len(set(ids)) != len(ids)
            or {lane.get('id') for lane in lanes} != set(ids)
            or len(lanes) != len(ids)):
        raise ValueError('LANE_EDGE_ID_MISMATCH')

    def world(p):
        return [p[k]-origin_xy_m[k] for k in (0, 1)]

    graph['nodes'] = {key: world(p) for key, p in nodes.items()}
    for edge in edges:
        if (edge.get('u') not in nodes or edge.get('v') not in nodes
                or not finite(edge.get('cost_m'))
                or edge['cost_m'] < math.dist(nodes[edge['u']], nodes[edge['v']])-1e-7):
            raise ValueError('INVALID_FIXED_ROAD_EDGE')
        if 'geometry' in edge:
            if len(edge['geometry']) < 2 or any(not _point(p) for p in edge['geometry']):
                raise ValueError('INVALID_FIXED_ROAD_GEOMETRY')
            edge['geometry'] = [world(p) for p in edge['geometry']]
    for lane in lanes:
        for side in ('left', 'right'):
            points = lane.get(side)
            if not isinstance(points, list) or len(points) < 2 or any(not _point(p) for p in points):
                raise ValueError('LANE_BOUNDARIES_REQUIRED')
            lane[side] = [world(p) for p in points]
    graph.update(frame_id='world', execution_authorized=False)
    boxes = []
    for box in obstacles:
        center, size = box.get('center_xy_m'), box.get('size_xyz_m')
        if not _point(center) or not _point(size, 3) or any(not 0 < v <= 100 for v in size):
            raise ValueError('INVALID_STATIC_OBSTACLE')
        boxes.append(dict(center_xy_m=world(center), size_xyz_m=list(size), source='known_static_scenario'))
    polygons = [lane['left']+list(reversed(lane['right'])) for lane in lanes]
    points = [p for poly in polygons for p in poly]
    origin = [math.floor((min(p[k] for p in points)-resolution)/resolution)*resolution for k in (0, 1)]
    width, height = [math.ceil((max(p[k] for p in points)+resolution-origin[k])/resolution) for k in (0, 1)]
    if width > 2048 or height > 2048 or width*height > max_cells:
        raise ValueError('FIXED_ENVIRONMENT_GRID_LIMIT')

    def occupied(x, y):
        if any(x <= b['center_xy_m'][0]+b['size_xyz_m'][0]/2
               and x+resolution >= b['center_xy_m'][0]-b['size_xyz_m'][0]/2
               and y <= b['center_xy_m'][1]+b['size_xyz_m'][1]/2
               and y+resolution >= b['center_xy_m'][1]-b['size_xyz_m'][1]/2 for b in boxes):
            return 1
        return int(not all(any(inside([x+dx*resolution, y+dy*resolution], poly) for poly in polygons)
                           for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1), (.5, .5))))

    geometry = dict(network=graph, transform=dict(source='map_local', target='world',
        translation_xy_m=[-v for v in origin_xy_m], yaw_rad=0., scale=1.), obstacles=boxes)
    grid = dict(schema_version='p2-grid-0.1', map_id='fixed-road-environment',
                revision=digest(geometry), frame_id='world', resolution_m=resolution,
                origin_xy_m=origin, cells=[[occupied(origin[0]+x*resolution, origin[1]+y*resolution)
                                         for x in range(width)] for y in range(height)])
    Grid.parse(grid)
    env = dict(schema_version='p2-fixed-road-environment-0.1', **geometry, lanes=deepcopy(lanes), grid=grid,
               source_network_sha256=digest(network), execution_authorized=False,
               limitations=['synthetic/static source truth, not perception',
                            'five-point raster approximation, not exact polygon clipping',
                            'all roads retained; no implied lane-change permission',
                            'not yet consumed by P1 or the live console'])
    return dict(env, environment_sha256=digest(env))


def route_context(environment, start, goal, *, algorithm='astar', closed_lanes=()):
    """Query in fixed world coordinates; never modifies the environment."""
    env = {k: v for k, v in environment.items() if k != 'environment_sha256'}
    if environment.get('environment_sha256') != digest(env):
        raise ValueError('ENVIRONMENT_IDENTITY_MISMATCH')
    if not _point(start, 3) or not _point(goal) or algorithm not in ('astar', 'dijkstra'):
        raise ValueError('INVALID_FIXED_ROUTE_QUERY')
    ids = {e['id'] for e in env['network']['edges']}
    if len(set(closed_lanes)) != len(closed_lanes) or any(i not in ids for i in closed_lanes):
        raise ValueError('UNKNOWN_OR_DUPLICATE_CLOSED_LANE')
    grid = env['grid']; ox, oy = grid['origin_xy_m']; resolution = grid['resolution_m']

    def free(point):
        x, y = math.floor((point[0]-ox)/resolution), math.floor((point[1]-oy)/resolution)
        return 0 <= y < len(grid['cells']) and 0 <= x < len(grid['cells'][0]) and grid['cells'][y][x] == 0

    if not free(start) or not free(goal):
        plan = dict(status='not_found', reason='ENDPOINT_NOT_DRIVABLE', edges=[], poses=[])
    else:
        plan = route(env['network'], list(start[:2]), list(goal), algorithm=algorithm,
                     blocked=closed_lanes, edge_snap=True, snap_limit_m=1.)
    semantic = dict(environment_sha256=environment['environment_sha256'], start_pose=list(start),
                    goal_xy_m=list(goal), algorithm=algorithm, closed_lanes=sorted(closed_lanes),
                    status=plan['status'], reason=plan['reason'], edges=plan['edges'], poses=plan['poses'])
    return dict(schema_version='p2-road-route-context-0.1', **semantic, route_sha256=digest(semantic),
                global_plan=plan, route_lanes=deepcopy([lane for lane in env['lanes'] if lane['id'] in plan['edges']]),
                execution_authorized=False,
                limitation='topology and endpoint point-check only; local footprint/path checks still required')
