"""Known static planar cases; Gazebo collision entities and P2 grid share input."""
import hashlib
import json

from ..planning.geometry import digest
from ..planning.road_network import lanelet_network
from ..planning.road_scene import scene

ROAD_WORLDS=('karlsruhe-road','karlsruhe-road-obstacle','karlsruhe-road-blocked')


def load_road_scene(maps, name, *, vehicle_profile=None):
    if name not in ROAD_WORLDS:raise ValueError('UNKNOWN_ROAD_SCENARIO')
    query=json.loads((maps/'karlsruhe-execution.json').read_text(encoding='utf-8'))
    source=json.loads((maps/'karlsruhe.source.json').read_text(encoding='utf-8'))
    if hashlib.sha256((maps/'karlsruhe.osm').read_bytes()).hexdigest()!=source['sha256']:
        raise ValueError('ROAD_SOURCE_MAP_HASH_MISMATCH')
    network=lanelet_network(maps/'karlsruhe.osm')
    clear=scene(network,query['start'],query['goal'])
    if name=='karlsruhe-road':return clear
    cases=json.loads((maps/'karlsruhe-static-obstacles.json').read_text(encoding='utf-8'))
    if cases['frame_id']!='world':raise ValueError('STATIC_CASE_FRAME_MISMATCH')
    chosen=cases['cases'][name]
    geometry=chosen.get('small_car_obstacles',chosen['obstacles']) if vehicle_profile=='limo' else chosen['obstacles']
    obstacles=[dict(center_xy_m=[b['center_xy_m'][k]+query['start'][k] for k in (0,1)],size_xyz_m=b['size_xyz_m']) for b in geometry]
    bundle=scene(network,query['start'],query['goal'],obstacles=obstacles)
    bundle['nominal_grid']=clear['local_grid']
    bundle['obstacle_scenario']=dict(name=name,source=cases['source'],description=chosen['description'],config_sha256=digest(cases))
    bundle['obstacle_scenario']['vehicle_profile']=vehicle_profile or 'legacy'
    bundle.pop('scene_sha256',None);bundle['scene_sha256']=digest(bundle)
    return bundle
