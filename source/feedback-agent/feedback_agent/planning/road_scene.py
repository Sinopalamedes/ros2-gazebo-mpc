"""Offline common-source road scene. Does not grant P1 execution authority.

Existing Lanelet preview semantics are retained: no inferred lane-change permission.
Static boxes are scenario truth, not sensor observations. The generated world has
no vehicle/controller; the P1 launcher must explicitly consume and verify it.
"""
from copy import deepcopy
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from .geometry import digest, finite, Grid, validate_candidate
from .lanelet_preview import inside
from .road_network import route


def checkpoints(poses, horizon=12.):
    """Automatically sampled route anchors, not user-entered mission points."""
    result=[];distance=0.
    for a,b in zip(poses,poses[1:]):
        length=math.dist(a,b)
        if length<1e-9:continue
        remaining=length;first=list(a)
        while distance+remaining>=horizon:
            step=horizon-distance;point=[first[k]+step/remaining*(b[k]-first[k]) for k in (0,1)]
            result.append(point);first=point;remaining-=step;distance=0.
        distance+=remaining
    if not result or math.dist(result[-1],poses[-1])>.05:result.append(list(poses[-1]))
    return result


def approach_reference(grid,vehicle,start,nominal,risk):
    """Stop before the first unsafe segment, keeping a checked stand-off."""
    poses=nominal['poses']
    index=risk.get('segment_index',0)
    prefix=deepcopy(poses[:max(0,index)])
    removed=0.
    while len(prefix)>1 and removed<.6:
        removed+=math.dist(prefix[-1][:2],prefix[-2][:2])
        prefix.pop()
    if len(prefix)<2 or sum(math.dist(a[:2],b[:2]) for a,b in zip(prefix,prefix[1:]))<.3:
        return dict(status='not_found',reason='OBSTACLE_TOO_CLOSE_FOR_APPROACH',poses=[])
    checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
        start_pose=start,goal_xy_m=prefix[-1][:2],poses=prefix))
    if checked['status']!='valid':
        return dict(status='not_found',reason='APPROACH_CHECK_FAILED',poses=[],validation=checked)
    return dict(status='found',reason='APPROACH_STOP_POINT_VALIDATED',poses=prefix,validation=checked,
                stand_off_m=.6,algorithm='collision-checked-road-prefix')


def plan_road(bundle,vehicle,start,goal,selection,*,approach=False):
    from .navigation import options, quintic
    from .search import search
    selected=options(selection)
    if selected['global_planner']=='clearance_astar':raise ValueError('CLEARANCE_ASTAR_REQUIRES_GRID_SCENE')
    if selected['local_planner']=='curvature_hybrid_astar':raise ValueError('CURVATURE_PLANNER_REQUIRES_GRID_SCENE')
    global_plan=route(bundle['network'],start[:2],goal,algorithm=selected['global_planner'],
                      blocked=bundle['closed_lanes'],edge_snap=True,snap_limit_m=1.)
    output=dict(schema_version='p2-navigation-1',selection=selected,start_pose=start,goal_xy_m=goal,
                map_sha256=digest(bundle['local_grid']),vehicle_sha256=digest(vehicle),
                road_scene_sha256=bundle['scene_sha256'],global_plan=global_plan,
                network={k:bundle['network'][k] for k in ('nodes','edges')},
                status='not_found',reason=global_plan['reason'],execution_authorized=False)
    if global_plan['status']!='found':return output
    waypoints=checkpoints(global_plan['poses'])
    # The final requested goal must be reached; snapping alone is not completion.
    waypoints[-1]=list(goal)
    local_goal=waypoints[0]
    def solve(grid):
        if selected['local_planner']=='guided_hybrid_astar':
            return search(grid,vehicle,start,local_goal,seconds=2.,
                          guide=global_plan['poses'],guide_limit_m=.75)
        if selected['local_planner']=='quintic_reference':
            return quintic(grid,vehicle,start,local_goal,seconds=3.)
        from .road_reference import guide_candidate
        guided=guide_candidate(grid,vehicle,start,local_goal,global_plan['poses'],
                               detour=selected['decision']=='static_detour')
        if guided['status']=='found':return guided
        # Explicit legacy fallback retains collision feasibility, not guide quality.
        fallback=search(grid,vehicle,start,local_goal,seconds=1.5)
        fallback['road_guide_fallback']=guided
        return fallback
    nominal=None;risk=None
    if bundle.get('nominal_grid') and bundle['obstacles']:
        nominal=solve(bundle['nominal_grid'])
        if nominal['status']=='found':
            risk=validate_candidate(dict(schema_version='p2-path-check-0.1',map=bundle['local_grid'],vehicle=vehicle,
                start_pose=start,goal_xy_m=local_goal,poses=nominal['poses']))
    approaching=bool(approach and risk and risk['reason']=='COLLISION')
    if approaching:
        local=approach_reference(bundle['local_grid'],vehicle,start,nominal,risk)
        if local['status']=='found':
            local_goal=local['poses'][-1][:2]
            index=risk.get('segment_index',0)
            remaining=2.
            while index<len(nominal['poses'])-1 and remaining>0:
                remaining-=math.dist(nominal['poses'][index][:2],nominal['poses'][index+1][:2])
                index+=1
            recovery_point=nominal['poses'][index][:2]
            candidates=[local_goal,recovery_point]+waypoints
            waypoints=[]
            for point in candidates:
                if not waypoints or math.dist(point,waypoints[-1])>.1:
                    waypoints.append(point)
    elif selected['decision']=='conservative_stop' and bundle.get('nominal_grid'):
        local=(dict(status='not_found',reason='POLICY_STOP_NOMINAL_REFERENCE_BLOCKED',poses=[])
               if risk is None or risk['status']!='valid' else solve(bundle['local_grid']))
    elif selected['decision']=='conservative_stop':
        from .navigation import plan
        candidate=plan(bundle['local_grid'],vehicle,start,local_goal,selected)
        local=candidate.get('local_plan') or dict(status='not_found',reason=candidate['reason'],poses=[])
    else:
        local=solve(bundle['local_grid'])
    if local['status']=='found':
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=bundle['local_grid'],vehicle=vehicle,
                                       start_pose=start,goal_xy_m=local_goal,poses=local['poses']))
        if checked['status']!='valid':local=dict(status='not_found',reason='ROAD_CORRIDOR_CHECK_FAILED',poses=[])
    output.update(status=local['status'],reason=local['reason'],local_plan=local,waypoints=waypoints,
                  local_goal_xy_m=local_goal,local_horizon_m=12.,segment_mode='stop and verify between route-derived checkpoints')
    output['obstacle_approach']=approaching and local['status']=='found'
    blocked=bool(risk and risk['status']!='valid')
    decision=('APPROACH_OBSTACLE' if output['obstacle_approach'] else
              'STOP_BLOCKED_NOMINAL' if local['reason']=='POLICY_STOP_NOMINAL_REFERENCE_BLOCKED' else
              'STOP_NO_VALID_LOCAL_PATH' if local['status']!='found' else
              'DETOUR_STATIC_OBSTACLE' if blocked else 'FOLLOW_ROAD_REFERENCE')
    output['avoidance']=dict(selected=decision,policy=selected['decision'],obstacle_count=len(bundle['obstacles']),
        source='known_static_scenario; shared Gazebo collision geometry and planar occupancy, not perception',
        nominal_check=risk,nominal_reference=nominal.get('poses',[]) if nominal else [],
        local_status=local['status'],local_reason=local['reason'],road_scene_sha256=bundle['scene_sha256'],
        scope='2D footprint/corridor planning; not 3D perception, lane change or dynamic avoidance')
    return output


def verify_world(bundle,path,step_size):
    """Independent check of P1 numeric world geometry against the source scene."""
    world=ET.parse(path).getroot().find('world')
    if (world is None or world.get('name')!='vehicle_execution' or world.findall('include') or world.findall('actor')
            or float(world.findtext('physics/max_step_size'))!=step_size):raise ValueError('ROAD_WORLD_MISMATCH')
    expected={'ground':([0,0,-.1,0,0,0],[100,100,.2],True)}
    for i,lane in enumerate(bundle['route_lanes']):
        for side in ('left','right'):
            for j,(a,b) in enumerate(zip(lane[side],lane[side][1:])):
                length=math.dist(a,b)
                if length>1e-6:
                    expected[f'road_boundary_{i}_{side}_{j}']=([(a[0]+b[0])/2,(a[1]+b[1])/2,.015,0,0,math.atan2(b[1]-a[1],b[0]-a[0])],[length,.06,.02],False)
    for i,box in enumerate(bundle['obstacles']):
        x,y=box['center_xy_m'];size=box['size_xyz_m'];expected[f'road_obstacle_{i}']=([x,y,size[2]/2,0,0,0],size,True)
    models=world.findall('model')
    if len(models)!=len(expected) or {m.get('name') for m in models}!=set(expected):raise ValueError('ROAD_WORLD_MODELS_MISMATCH')
    def equal(text,values):return text is not None and len(text.split())==len(values) and all(abs(float(a)-b)<1e-8 for a,b in zip(text.split(),values))
    for model in models:
        pose,size,collision=expected[model.get('name')];links=model.findall('link')
        if model.findtext('static')!='true' or model.find('pose') is not None or len(links)!=1:raise ValueError('ROAD_WORLD_MODEL_INVALID')
        body=links[0]
        if not equal(body.findtext('pose'),pose):raise ValueError('ROAD_WORLD_POSE_MISMATCH')
        if len(body.findall('collision'))!=int(collision):raise ValueError('ROAD_WORLD_COLLISION_MISMATCH')
        if collision and not equal(body.findtext('collision/geometry/box/size'),size):raise ValueError('ROAD_WORLD_SIZE_MISMATCH')
        if model.get('name')!='ground' and not equal(body.findtext('visual/geometry/box/size'),size):raise ValueError('ROAD_WORLD_VISUAL_MISMATCH')
    return dict(status='verified',scene_sha256=bundle['scene_sha256'],world_sha256=__import__('hashlib').sha256(Path(path).read_bytes()).hexdigest())


def scene(network, start, goal, *, obstacles=(), closed_lanes=(), algorithm='astar', resolution=.25):
    if (network.get('frame_id')!='map_local' or len(start)!=3 or len(goal)!=2
            or any(not finite(v) for v in [*start,*goal])
            or not finite(resolution) or not .1<=resolution<=1.):
        raise ValueError('INVALID_ROAD_SCENE_INPUT')
    graph=deepcopy(network)
    if not graph.get('lanes'):raise ValueError('LANE_BOUNDARIES_REQUIRED')
    ids={e['id'] for e in graph['edges']}
    if len(set(closed_lanes))!=len(closed_lanes) or any(i not in ids for i in closed_lanes):
        raise ValueError('UNKNOWN_OR_DUPLICATE_CLOSED_LANE')
    # Rigid transform: origin at requested start; yaw unchanged, never scaled.
    def world(p):return [p[0]-start[0],p[1]-start[1]]
    graph['nodes']={key:world(p) for key,p in graph['nodes'].items()}
    for edge in graph['edges']:
        if 'geometry' in edge:edge['geometry']=[world(p) for p in edge['geometry']]
    for lane in graph['lanes']:
        for side in ('left','right'):lane[side]=[world(p) for p in lane[side]]
    graph.update(frame_id='world',execution_authorized=False)
    boxes=[]
    for box in obstacles:
        center=box.get('center_xy_m',[]);size=box.get('size_xyz_m',[])
        if (len(center)!=2 or len(size)!=3 or any(not finite(v) for v in [*center,*size])
                or any(not 0<v<=100 for v in size)):
            raise ValueError('INVALID_STATIC_OBSTACLE')
        # Inputs use map_local; both raster and Gazebo use this single transformed list.
        boxes.append(dict(center_xy_m=world(center),size_xyz_m=list(size),source='known_static_scenario'))
    result=route(graph,[0.,0.],world(goal),algorithm=algorithm,blocked=closed_lanes,
                 snap_limit_m=1.,edge_snap=True)
    # Scene identity describes geometry and route selection, not CPU scheduling.
    # Runtime planning results still retain their elapsed time separately.
    result.pop('elapsed_s',None)
    bundle=dict(schema_version='p2-road-scene-0.1',source_network_sha256=digest(network),
                transform=dict(source='map_local',target='world',translation_xy_m=[-start[0],-start[1]],yaw_rad=0.,scale=1.),
                start_pose=[0.,0.,start[2]],goal_xy_m=world(goal),network=graph,global_plan=result,
                closed_lanes=list(closed_lanes),obstacles=boxes,execution_authorized=False,
                limitations=['offline generated geometry; not a surveyed city digital twin',
                             'no dynamic perception or lane-change permissions',
                             'P1 world/spawn/identity integration not yet verified'])
    if result['status']!='found':return bundle
    selected=set(result['edges'])
    lanes=[lane for lane in graph['lanes'] if lane['id'] in selected]
    if not lanes:raise ValueError('ROUTE_HAS_NO_LANE_BOUNDARIES')
    # Route corridor only. Adjacent polygons are not automatically legal to enter.
    polygons=[lane['left']+list(reversed(lane['right'])) for lane in lanes]
    points=result['poses'];padding=3.
    origin=[math.floor((min(p[k] for p in points)-padding)/resolution)*resolution for k in (0,1)]
    width,height=[math.ceil((max(p[k] for p in points)+padding-origin[k])/resolution) for k in (0,1)]
    if width*height>50000:raise ValueError('ROAD_SCENE_GRID_LIMIT_USE_ROLLING_WINDOW')
    def blocked(x0,y0):
        x1,y1=x0+resolution,y0+resolution
        if any(x0<=b['center_xy_m'][0]+b['size_xyz_m'][0]/2
               and x1>=b['center_xy_m'][0]-b['size_xyz_m'][0]/2
               and y0<=b['center_xy_m'][1]+b['size_xyz_m'][1]/2
               and y1>=b['center_xy_m'][1]-b['size_xyz_m'][1]/2 for b in boxes):return 1
        samples=[(x0+dx*resolution,y0+dy*resolution) for dx,dy in ((0,0),(1,0),(0,1),(1,1),(.5,.5))]
        return 0 if all(any(inside(p,poly) for poly in polygons) for p in samples) else 1
    revision=digest(dict(source=bundle['source_network_sha256'],transform=bundle['transform'],
                         obstacles=boxes,closed_lanes=list(closed_lanes),selected=sorted(selected)))
    grid=dict(schema_version='p2-grid-0.1',map_id='road-scene-corridor',revision=revision,frame_id='world',
              resolution_m=resolution,origin_xy_m=origin,
              cells=[[blocked(origin[0]+x*resolution,origin[1]+y*resolution) for x in range(width)] for y in range(height)])
    Grid.parse(grid)
    bundle.update(local_grid=grid,route_lanes=lanes,rasterization='corners + center in route lane union; approximate, not exact polygon clipping')
    bundle['scene_sha256']=digest(bundle)
    return bundle


def world_sdf(bundle):
    """Gazebo geometry scaffold, no vehicle or authority to run a motion task."""
    root=ET.Element('sdf',version='1.9');world=ET.SubElement(root,'world',name='road_scene')
    for name,filename in [('Physics','gz-sim-physics-system'),('UserCommands','gz-sim-user-commands-system'),
                          ('SceneBroadcaster','gz-sim-scene-broadcaster-system')]:
        ET.SubElement(world,'plugin',filename=filename,name='gz::sim::systems::'+name)
    light=ET.SubElement(world,'light',name='sun',type='directional')
    ET.SubElement(light,'direction').text='-.5 .2 -1'
    ET.SubElement(light,'diffuse').text='.9 .9 .9 1'
    def box(name,pose,size,color,collision=False):
        model=ET.SubElement(world,'model',name=name);ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text=' '.join(map(str,pose));link=ET.SubElement(model,'link',name='body')
        visual=ET.SubElement(link,'visual',name='visual')
        for element in [visual]+([ET.SubElement(link,'collision',name='collision')] if collision else []):
            geometry=ET.SubElement(element,'geometry');shape=ET.SubElement(geometry,'box')
            ET.SubElement(shape,'size').text=' '.join(map(str,size))
        material=ET.SubElement(visual,'material');ET.SubElement(material,'diffuse').text=color
        ET.SubElement(material,'ambient').text=color
    grid=bundle.get('local_grid')
    if grid:
        ox,oy=grid['origin_xy_m'];w=len(grid['cells'][0])*grid['resolution_m'];h=len(grid['cells'])*grid['resolution_m']
        box('ground',[ox+w/2,oy+h/2,-.05,0,0,0],[w,h,.1],'.18 .2 .18 1',True)
    for index,lane in enumerate(bundle.get('route_lanes',[])):
        for side in ('left','right'):
            for j,(a,b) in enumerate(zip(lane[side],lane[side][1:])):
                length=math.dist(a,b)
                if length>1e-6:
                    box(f'boundary_{index}_{side}_{j}',[(a[0]+b[0])/2,(a[1]+b[1])/2,.015,0,0,math.atan2(b[1]-a[1],b[0]-a[0])],
                        [length,.06,.02],'.9 .9 .8 1')
    for i,b in enumerate(bundle['obstacles']):
        x,y=b['center_xy_m'];sx,sy,sz=b['size_xyz_m']
        box(f'static_obstacle_{i}',[x,y,sz/2,0,0,0],[sx,sy,sz],'.8 .3 .1 1',True)
    return ET.tostring(root,encoding='unicode')
