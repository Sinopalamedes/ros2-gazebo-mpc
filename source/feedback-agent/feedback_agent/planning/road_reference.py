"""Bounded smooth road-guide candidates, independently checked before use."""
import math
import time
from .geometry import validate_candidate


def mission_seconds(navigation):
    """Bounded wall budget: 2x nominal travel plus stop/verification allowance."""
    if not navigation or not navigation.get('road_scene_sha256'):return 90
    path=navigation['global_plan']['poses']
    length=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
    speed=max(.1,float(navigation.get('desired_speed_mps',.5)))
    if navigation.get('obstacle_approach'):
        # Stop, acquire a scan, and negotiate the tight detour before cruising.
        # This is a wall mission allowance, separate from per-action/control limits.
        return min(600,max(180,math.ceil(2*length/speed+180)))
    return min(180,max(90,math.ceil(2*length/speed+30)))


def guide_candidate(grid, vehicle, start, goal, guide, *, seconds=1.5, detour=True):
    began=time.monotonic()
    # Crop at the nearest goal projection, not the route's final endpoint.
    projections=[]
    for i,(a,b) in enumerate(zip(guide,guide[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1];n=dx*dx+dy*dy
        if n:
            t=max(0.,min(1.,((goal[0]-a[0])*dx+(goal[1]-a[1])*dy)/n))
            projections.append((math.hypot(goal[0]-a[0]-t*dx,goal[1]-a[1]-t*dy),i,math.atan2(dy,dx)))
    if not projections:return dict(status='not_found',reason='ROAD_GUIDE_EMPTY',poses=[])
    _,end,goal_yaw=min(projections)
    starts=[]
    for i,(a,b) in enumerate(zip(guide,guide[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1];squared=dx*dx+dy*dy
        if squared:
            ratio=max(0.,min(1.,((start[0]-a[0])*dx+(start[1]-a[1])*dy)/squared))
            starts.append((math.hypot(start[0]-a[0]-ratio*dx,start[1]-a[1]-ratio*dy),i))
    _,begin=min(starts)
    if begin>end:return dict(status='not_found',reason='ROAD_GOAL_BEHIND_START',poses=[])
    knots=[list(start[:2])]+[list(p[:2]) for p in guide[begin+1:end+1]]+[list(goal)]
    knots=[p for i,p in enumerate(knots) if not i or math.dist(p,knots[i-1])>1e-5]
    if len(knots)<2:return dict(status='not_found',reason='ROAD_GUIDE_EMPTY',poses=[])
    # Survey centerlines are piecewise linear. Diffuse short-scale corners before
    # constructing tangents; endpoints stay fixed and safety is checked afterwards.
    for _ in range(12):
        knots=[knots[0]]+[[.25*knots[i-1][k]+.5*knots[i][k]+.25*knots[i+1][k]
                           for k in (0,1)] for i in range(1,len(knots)-1)]+[knots[-1]]
    # Do not force a full-size car through every noisy sub-metre survey vertex.
    # Keep a sparse guide with enough distance to attain its endpoint tangents.
    spacing=1. if vehicle['minimum_turning_radius_m']<1. else 3.
    sparse=[knots[0]]
    for p in knots[1:-1]:
        if math.dist(sparse[-1],p)>=spacing and math.dist(p,knots[-1])>=spacing:sparse.append(p)
    knots=sparse+[knots[-1]]
    stations=[0.]
    for a,b in zip(knots,knots[1:]):stations.append(stations[-1]+math.dist(a,b))
    total=stations[-1];failures=[];valid=[];obstacle_station=None
    for offset in ((0.,.2,-.2,.4,-.4,.6,-.6,.8,-.8,1.,-1.) if detour else (0.,)):
        if time.monotonic()-began>=seconds:break
        points=[]
        for i,p in enumerate(knots):
            a,b=knots[max(0,i-1)],knots[min(len(knots)-1,i+1)]
            yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            station=stations[i]
            if obstacle_station is None:
                weight=math.sin(math.pi*station/total)**2
            else:
                ratio=station/obstacle_station if station<=obstacle_station else (total-station)/(total-obstacle_station)
                weight=math.sin(math.pi*ratio/2)**2
            shift=offset*weight
            points.append([p[0]-shift*math.sin(yaw),p[1]+shift*math.cos(yaw)])
        tangents=[]
        for i in range(len(points)):
            if i==0:yaw=start[2]
            elif i==len(points)-1:yaw=goal_yaw
            else:yaw=math.atan2(points[i+1][1]-points[i-1][1],points[i+1][0]-points[i-1][0])
            tangents.append((math.cos(yaw),math.sin(yaw)))
        poses=[]
        for i,(a,b) in enumerate(zip(points,points[1:])):
            length=math.dist(a,b);sample_step=min(.1,vehicle['minimum_turning_radius_m']*.08)
            count=max(2,math.ceil(length/sample_step))
            for j in range(count+1):
                if i and j==0:continue
                t=j/count;u=t*t;v=u*t
                xy=[(2*v-3*u+1)*a[k]+(v-2*u+t)*length*tangents[i][k]+(-2*v+3*u)*b[k]+(v-u)*length*tangents[i+1][k] for k in (0,1)]
                d=[(6*u-6*t)*a[k]+(3*u-4*t+1)*length*tangents[i][k]+(-6*u+6*t)*b[k]+(3*u-2*t)*length*tangents[i+1][k] for k in (0,1)]
                poses.append(xy+[math.atan2(d[1],d[0])])
        if len(poses)>2048:continue
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
            start_pose=start,goal_xy_m=goal,poses=poses))
        if checked['status']=='valid':
            # Prefer the smallest road offset; curvature variation breaks ties.
            turns=[math.remainder(b[2]-a[2],2*math.pi)/math.dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:])]
            score=abs(offset)+.01*sum((b-a)**2 for a,b in zip(turns,turns[1:]))
            valid.append((score,poses,checked,offset))
            if offset==0.:break
        else:
            failures.append(checked['reason'])
            if offset==0. and spacing==1. and checked['reason']=='COLLISION':
                index=checked.get('segment_index',0)
                distance=sum(math.dist(a[:2],b[:2]) for a,b in zip(poses[:index],poses[1:index+1]))
                obstacle_station=min(total-.3,max(1.5,distance)) if total>1.8 else None
    if not valid:return dict(status='not_found',reason='NO_VALID_ROAD_GUIDE_CANDIDATE',poses=[],failures=failures)
    _,poses,checked,offset=min(valid,key=lambda x:x[0])
    return dict(status='found',reason='CANDIDATE_VALIDATED',poses=poses,validation=checked,
        algorithm='road-guide-cubic-hermite',road_offset_m=offset,goal_yaw_constrained=True,
        goal_yaw_rad=goal_yaw,elapsed_s=time.monotonic()-began)
