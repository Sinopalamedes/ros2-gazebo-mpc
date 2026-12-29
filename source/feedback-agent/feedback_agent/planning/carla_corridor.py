"""Bounded single-road map/global/local/static-decision integration.

Uses existing topology routing and swept-footprint validator. A course has one
route, not a city route-choice benchmark. Obstacles are known scenario squares.
"""
import math
from .geometry import digest,validate_candidate,ValidationBudget,finite
from .road_network import route,project_polyline


def corridor_plan(centerline,obstacles,*,map_identity,algorithm='astar',policy='detour',lane_width=8.,reference=None,start_yaw=None):
    if policy not in ('detour','stop'):raise ValueError('UNKNOWN_STATIC_POLICY')
    if not isinstance(map_identity,str) or not map_identity or not 2<=len(centerline)<=1000:
        raise ValueError('INVALID_CORRIDOR')
    if not finite(lane_width) or not 4<=lane_width<=8:raise ValueError('INVALID_LANE_WIDTH')
    for p in centerline:
        if len(p)!=2 or any(not finite(v) for v in p):raise ValueError('INVALID_POINT')
    for box in obstacles:
        if set(box)!={'x','y','size'} or any(not finite(v) for v in box.values()) or not 0<box['size']<=10:
            raise ValueError('INVALID_STATIC_BOX')
    # Query endpoints retain vehicle body room at map ends. A live adapter may
    # supply exact rear-axle reference points while map geometry stays separate.
    query=reference if reference is not None else centerline[4:-10]
    if len(query)<2:raise ValueError('ROUTE_TOO_SHORT')
    nodes={str(i):p for i,p in enumerate(query)}
    edges=[dict(id=str(i),u=str(i),v=str(i+1),cost_m=math.dist(a,b),geometry=[a,b])
           for i,(a,b) in enumerate(zip(query,query[1:]))]
    graph=dict(nodes=nodes,edges=edges)
    global_plan=route(graph,query[0],query[-1],algorithm=algorithm)
    if global_plan['status']!='found':raise ValueError('GLOBAL_ROUTE_FAILED')
    guide=global_plan['poses'];identity=digest(dict(map=map_identity,points=guide))
    resolution=.25;padding=5.
    origin=[math.floor(min(p[k] for p in centerline)-padding) for k in (0,1)]
    width,height=[math.ceil((max(p[k] for p in centerline)+padding-origin[k])/resolution) for k in (0,1)]
    if width*height>100000:raise ValueError('CORRIDOR_GRID_BUDGET')
    cells=[]
    # Conservative free cells: segment-distance plus cell half diagonal stays in road.
    half=lane_width/2-math.sqrt(2)*resolution/2
    segments=[(a,b,min(a[0],b[0])-half,max(a[0],b[0])+half,min(a[1],b[1])-half,max(a[1],b[1])+half)
              for a,b in zip(centerline,centerline[1:])]
    for j in range(height):
        row=[];y=origin[1]+(j+.5)*resolution
        for i in range(width):
            x=origin[0]+(i+.5)*resolution
            free=False
            for a,b,xmin,xmax,ymin,ymax in segments:
                if xmin<=x<=xmax and ymin<=y<=ymax:
                    dx,dy=b[0]-a[0],b[1]-a[1];n=dx*dx+dy*dy
                    t=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/n)) if n else 0.
                    if math.hypot(x-a[0]-t*dx,y-a[1]-t*dy)<=half:free=True;break
            occupied=any(abs(x-o['x'])<=o['size']/2+resolution/2 and abs(y-o['y'])<=o['size']/2+resolution/2 for o in obstacles)
            row.append(0 if free and not occupied else 1)
        cells.append(row)
    grid=dict(schema_version='p2-grid-0.1',map_id='carla-corridor',revision=map_identity[:32],frame_id='world',
              resolution_m=resolution,origin_xy_m=origin,cells=cells)
    vehicle=dict(schema_version='p2-vehicle-geometry-0.1',profile_id='prius',revision='bounded-v1',frame_id='world',
                 reference_point='rear_axle',front_m=3.7,rear_m=1.1,half_width_m=.9,tracking_margin_m=.15,
                 minimum_turning_radius_m=4.2,source='conservative Prius envelope; CARLA comparison only')
    stations=[0.]
    for a,b in zip(guide,guide[1:]):stations.append(stations[-1]+math.dist(a,b))
    failures=[];chosen=None
    for offset in ((0.,1.8,-1.8,2.,-2.,2.2,-2.2) if policy=='detour' else (0.,)):
        points=[]
        for index,p in enumerate(guide):
            a,b=guide[max(0,index-1)],guide[min(len(guide)-1,index+1)]
            yaw=math.atan2(b[1]-a[1],b[0]-a[0]);shift=offset*math.sin(math.pi*stations[index]/stations[-1])**2
            points.append([p[0]-shift*math.sin(yaw),p[1]+shift*math.cos(yaw)])
        poses=[]
        for index,p in enumerate(points):
            a,b=points[max(0,index-1)],points[min(len(points)-1,index+1)]
            poses.append(p+[math.atan2(b[1]-a[1],b[0]-a[0])])
        if start_yaw is not None:
            if not finite(start_yaw):raise ValueError('INVALID_START_YAW')
            poses[0][2]=start_yaw
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
            start_pose=poses[0],goal_xy_m=poses[-1][:2],poses=poses),budget=ValidationBudget(seconds=10.))
        if checked['status']=='valid':
            deviations=[project_polyline(point[:2],guide)[0][0] for point in poses]
            chosen=dict(poses=poses,offset_m=offset,validation=checked,global_route_sha256=identity,
                        guide_deviation_max_m=max(deviations),guide_deviation_rms_m=math.sqrt(sum(d*d for d in deviations)/len(deviations)),
                        length_m=sum(math.dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:])))
            break
        failures.append(dict(offset_m=offset,reason=checked['reason'],segment=checked['segment_index']))
    decision=('FOLLOW_GLOBAL_ROUTE' if chosen and chosen['offset_m']==0 else 'DETOUR_STATIC_OBSTACLE' if chosen else
              'STOP_BLOCKED_GLOBAL_ROUTE' if policy=='stop' else 'STOP_NO_FEASIBLE_PATH')
    return dict(schema_version='p2-carla-corridor-1',map_identity=map_identity,global_route_sha256=identity,
                map_centerline=centerline,lane_width_m=lane_width,
                global_plan=global_plan,local_plan=chosen,decision=decision,failures=failures,
                obstacle_source='known_static_scenario',obstacles=obstacles,execution_ready=chosen is not None,
                scope='single-road synthetic corridor; no traffic-rule or dynamic-object claim')
