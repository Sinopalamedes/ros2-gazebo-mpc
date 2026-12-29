"""Explicit algorithm selection with shared footprint checks and fail-closed policies."""
from copy import deepcopy
import math
import time

from .geometry import Grid, Vehicle, digest, finite, validate_candidate
from .road_network import grid_network, route
from .search import search
from .route_alternative import alternative_route

ALGORITHMS = dict(global_planners=['astar','dijkstra','clearance_astar'],local_planners=['hybrid_astar','quintic_reference','guided_hybrid_astar','curvature_hybrid_astar'],
                  decisions=['static_detour','conservative_stop'])


def options(value):
    value = dict(value or {})
    result=dict(global_planner=value.get('global_planner','astar'),local_planner=value.get('local_planner','hybrid_astar'),
                decision=value.get('decision','static_detour'))
    for key,registry in [('global_planner','global_planners'),('local_planner','local_planners'),('decision','decisions')]:
        if result[key] not in ALGORITHMS[registry]:raise ValueError('UNKNOWN_'+key.upper())
    return result


def clearance_guide_grid(grid, vehicle):
    """Point-guide clearance heuristic, NOT a replacement for oriented footprint checks."""
    radius=vehicle['half_width_m']+vehicle['tracking_margin_m']
    res=grid['resolution_m'];n=math.ceil(radius/res)
    if n>40:raise ValueError('GLOBAL_INFLATION_BUDGET')
    offsets=[(dx,dy) for dy in range(-n,n+1) for dx in range(-n,n+1) if math.hypot(dx,dy)*res<=radius]
    occupied=[(x,y) for y,row in enumerate(grid['cells']) for x,c in enumerate(row) if c!=0]
    if len(offsets)*len(occupied)>2_000_000:raise ValueError('GLOBAL_INFLATION_BUDGET')
    result=deepcopy(grid);height=len(result['cells']);width=len(result['cells'][0])
    for x,y in occupied:
        for dx,dy in offsets:
            if 0<=x+dx<width and 0<=y+dy<height:result['cells'][y+dy][x+dx]=1
    result['revision']='clearance-guide-'+digest(grid)
    return result,radius


def quintic(grid, vehicle, start, goal, *, seconds=2.):
    """Forward quintic Hermite candidates in the starting frame, not a full Frenet EM planner."""
    began=time.monotonic(); c,s=math.cos(start[2]),math.sin(start[2]); dx,dy=goal[0]-start[0],goal[1]-start[1]
    u,v=dx*c+dy*s,-dx*s+dy*c; failures=[];found=[]
    if u<=.1:return dict(status='not_found',reason='QUINTIC_GOAL_NOT_FORWARD',poses=[],elapsed_s=time.monotonic()-began)
    for angle in (math.atan2(v,u),0.,math.atan2(v,u)+.2,math.atan2(v,u)-.2):
        if time.monotonic()-began>=seconds:break
        slope=math.tan(angle)*u
        a,b,d=10*v-4*slope,-15*v+7*slope,6*v-3*slope
        count=max(2,math.ceil((u+abs(v)*2)/.08)); poses=[]
        if count>2047:return dict(status='not_found',reason='LOCAL_PATH_SIZE_LIMIT',poses=[])
        for i in range(count+1):
            t=i/count; x=u*t; y=a*t**3+b*t**4+d*t**5
            yaw=start[2]+math.atan((3*a*t*t+4*b*t**3+5*d*t**4)/u)
            poses.append([start[0]+x*c-y*s,start[1]+x*s+y*c,yaw])
        check=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
                                      start_pose=start,goal_xy_m=goal,poses=poses))
        if check['status']=='valid':found.append((sum(math.dist(x[:2],y[:2]) for x,y in zip(poses,poses[1:])),poses,check))
        else:failures.append(check)
    if not found:return dict(status='not_found',reason='QUINTIC_NO_VALID_CANDIDATE',poses=[],failures=failures,elapsed_s=time.monotonic()-began)
    _,poses,check=min(found,key=lambda x:x[0])
    return dict(status='found',reason='CANDIDATE_VALIDATED',poses=poses,validation=check,
                elapsed_s=time.monotonic()-began,algorithm='quintic-reference-candidates')


def plan(grid, vehicle, start, goal, selection=None):
    selected=options(selection);began=time.monotonic()
    if (not isinstance(start,list) or len(start)!=3 or not isinstance(goal,list) or len(goal)!=2
            or any(not finite(x) for x in start+goal)):
        raise ValueError('INVALID_NAVIGATION_ENDPOINTS')
    Grid.parse(grid);Vehicle.parse(vehicle)
    guide_grid,clearance=(clearance_guide_grid(grid,vehicle) if selected['global_planner']=='clearance_astar' else (grid,None))
    global_plan=route(grid_network(guide_grid),start[:2],goal,
                      algorithm='astar' if clearance is not None else selected['global_planner'],snap_limit_m=grid['resolution_m'])
    if clearance is not None:
        global_plan.update(guide_clearance_m=clearance,algorithm='clearance_astar',
                           clearance_scope='cell-center radial dilation for point guide only; runtime footprint uses original map')
    output=dict(schema_version='p2-navigation-1',selection=selected,map_sha256=digest(grid),
                vehicle_sha256=digest(vehicle),start_pose=start,goal_xy_m=goal,global_plan=global_plan,
                execution_authorized=False,status='not_found',reason=global_plan['reason'],local_plan=None)
    if global_plan['status']!='found':return output
    radius=3.0;res=grid['resolution_m'];ox,oy=grid['origin_xy_m']
    # The conservative policy refuses any direct-line occupied cell before searching a detour.
    if selected['decision']=='conservative_stop':
        count=max(1,math.ceil(math.dist(start[:2],goal)/(.5*res)))
        for i in range(count+1):
            x,y=[start[k]+(goal[k]-start[k])*i/count for k in (0,1)]
            ix,iy=math.floor((x-ox)/res),math.floor((y-oy)/res)
            if not (0<=iy<len(grid['cells']) and 0<=ix<len(grid['cells'][0])) or grid['cells'][iy][ix]!=0:
                return dict(output,reason='POLICY_STOP_DIRECT_ROUTE_BLOCKED',decision='STOP_NO_DISPATCH')
    from .curvature_search import search as curvature_search
    def solve(reference):
        # Restrict every candidate independently to the same finite coarse corridor.
        corridor=deepcopy(grid);nearby=set()
        for px,py in reference['poses']+[start[:2],goal]:
            ix,iy=int((px-ox)/res),int((py-oy)/res);n=math.ceil(radius/res)
            for y in range(max(0,iy-n),min(len(grid['cells']),iy+n+1)):
                for x in range(max(0,ix-n),min(len(grid['cells'][0]),ix+n+1)):
                    if math.hypot(ox+(x+.5)*res-px,oy+(y+.5)*res-py)<=radius:nearby.add((x,y))
        for y,row in enumerate(corridor['cells']):
            for x in range(len(row)):
                if (x,y) not in nearby:row[x]=1
        local=(curvature_search(corridor,vehicle,start,goal,guide=reference['poses'],guide_limit_m=.75)
               if selected['local_planner']=='curvature_hybrid_astar' else
               search(corridor,vehicle,start,goal,seconds=2.,guide=reference['poses'],guide_limit_m=.75)
               if selected['local_planner']=='guided_hybrid_astar' else
               search(corridor,vehicle,start,goal,seconds=2.) if selected['local_planner']=='hybrid_astar'
               else quintic(corridor,vehicle,start,goal))
        return local,corridor
    local,corridor=solve(global_plan)
    attempts=[dict(global_plan=global_plan,local_plan=local)]
    if (local['status']!='found' and clearance is not None and selected['decision']=='static_detour'
            and selected['local_planner'] in ('guided_hybrid_astar','curvature_hybrid_astar')):
        alternate=alternative_route(guide_grid,start[:2],goal,global_plan['poses'])
        if alternate['status']=='found':
            alternate.update(guide_clearance_m=clearance,clearance_scope=global_plan['clearance_scope'])
            local,corridor=solve(alternate);global_plan=alternate
            attempts.append(dict(global_plan=alternate,local_plan=local))
        else:attempts.append(dict(global_plan=alternate,local_plan=None))
    output.update(global_plan=global_plan,route_attempts=attempts,
                  selected_route_attempt=len(attempts)-1 if local['status']=='found' else None,
                  route_candidate_limit=2 if clearance is not None else 1)
    output.update(local_plan=local,status=local['status'],reason=local['reason'],
                  elapsed_s=time.monotonic()-began,decision='FOLLOW_VALIDATED_PATH' if local['status']=='found' else 'STOP_NO_DISPATCH',
                  corridor_sha256=digest(corridor),corridor_radius_m=radius)
    # Also validate against original map; corridor checks must never replace the runtime map.
    if local['status']=='found':
        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
            start_pose=start,goal_xy_m=goal,poses=local['poses']))
        if checked['status']!='valid':return dict(output,status='not_found',reason='RUNTIME_MAP_CHECK_FAILED')
        output['runtime_validation']=checked
    return output
