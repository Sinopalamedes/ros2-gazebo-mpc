"""Experimental forward search with ramped primitive curvature.

Geometric zero starting curvature is assumed, not measured actuator state.
The final circular connector permits a small bounded curvature jump. This is
not a full clothoid optimizer or proof of dynamic tracking feasibility.
"""
import heapq
import math
import time

from .geometry import Grid,Vehicle,ValidationBudget,collision,validate_candidate,finite,pose,digest
from .search import connector,guide_distance


def ramp(start,k0,k1,length=.5):
    count=max(1,math.ceil(length/.1));ds=length/count;x,y,yaw=start;poses=[]
    for i in range(count):
        curvature=k0+(k1-k0)*(i+.5)/count;turn=curvature*ds
        x+=ds*math.cos(yaw+turn/2);y+=ds*math.sin(yaw+turn/2);yaw+=turn
        poses.append((x,y,yaw))
    return poses


def search(map_document,vehicle_document,start_pose,goal_xy_m,*,seconds=2.,max_expansions=12000,
           guide=None,guide_limit_m=None):
    if not finite(seconds) or not 0<seconds<=10 or type(max_expansions) is not int or not 1<=max_expansions<=20000:
        raise ValueError('INVALID_SEARCH_BUDGET')
    if guide is not None:
        if (not isinstance(guide,list) or not 2<=len(guide)<=2048 or
                any(not isinstance(p,(list,tuple)) or len(p)!=2 or any(not finite(v) for v in p) for p in guide) or
                not finite(guide_limit_m) or not 0<guide_limit_m<=3.):
            raise ValueError('INVALID_SEARCH_GUIDE')
    elif guide_limit_m is not None:raise ValueError('INVALID_SEARCH_GUIDE')
    start=pose(start_pose)
    if not isinstance(goal_xy_m,list) or len(goal_xy_m)!=2 or any(not finite(v) or abs(v)>1e6 for v in goal_xy_m):
        raise ValueError('INVALID_GOAL')
    goal=goal_xy_m;grid=Grid.parse(map_document);vehicle=Vehicle.parse(vehicle_document)
    budget=ValidationBudget(seconds=seconds,samples=100000,cell_checks=10000000)
    nodes=[(start,0.,None,[])];queue=[(math.dist(start[:2],goal),0.,0)];best={};expanded=0;began=time.monotonic();reason='SEARCH_EXHAUSTED'
    def key(p,k):return (round((p[0]-grid.origin[0])/.2),round((p[1]-grid.origin[1])/.2),
                         round(p[2]/(math.pi/36))%72,round(k*vehicle.min_radius*2))
    def free(samples,previous):
        # Apply the same reference constraint to primitives AND direct goal connectors.
        if guide is not None and any(guide_distance(p,guide)>guide_limit_m for p in samples):return False
        radius=math.hypot(max(vehicle.front,vehicle.rear)+vehicle.margin,vehicle.half_width+vehicle.margin)
        for p in samples:
            bound=math.dist(previous[:2],p[:2])+radius*abs(p[2]-previous[2])
            if collision(grid,vehicle,previous,budget,extra=bound):return False
            previous=p
        return collision(grid,vehicle,samples[-1],budget) is None
    def result(poses=None,validation=None):
        return dict(schema_version='p2-search-result-0.1',status='found' if poses else 'not_found',
                    reason='CANDIDATE_VALIDATED' if poses else reason,poses=poses or [],validation=validation,
                    expanded=expanded,elapsed_s=time.monotonic()-began,map_sha256=grid.sha256,vehicle_sha256=vehicle.sha256,
                    algorithm='curvature-ramped-forward-hybrid-a-star-prototype',zero_start_curvature_assumed=True,
                    terminal_curvature_jump_limit_per_m=.05,primitive_length_m=.5,goal_yaw_constrained=False,
                    guide_constrained=guide is not None,guide_limit_m=guide_limit_m,
                    guide_sha256=digest(guide) if guide is not None else None,
                    limits=dict(seconds=seconds,max_expansions=max_expansions),execution_authorized=False)
    try:
        invalid=collision(grid,vehicle,start,budget)
        if invalid:
            reason='INVALID_START_'+invalid;return result()
        if guide is not None and guide_distance(start,guide)>guide_limit_m:
            reason='START_OUTSIDE_GUIDE_BAND';return result()
        best[key(start,0.)]=0.
        while queue:
            budget.check()
            if expanded>=max_expansions:reason='EXPANSION_LIMIT';break
            _,cost,index=heapq.heappop(queue);current,k,parent,_=nodes[index]
            if cost>best.get(key(current,k),math.inf)+1e-9:continue
            expanded+=1;tail=connector(current,goal,vehicle.min_radius,maximum_distance=10. if index==0 else 4.)
            if tail:
                ds=math.dist(current[:2],tail[0][:2]);tail_k=(tail[0][2]-current[2])/ds
                if abs(tail_k-k)<=.05 and free(tail,current):
                    chunks=[tail];cursor=index
                    while nodes[cursor][2] is not None:chunks.append(nodes[cursor][3]);cursor=nodes[cursor][2]
                    candidate=[list(start)]+[list(p) for chunk in reversed(chunks) for p in chunk]
                    if len(candidate)<=2048:
                        checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=map_document,vehicle=vehicle_document,
                            start_pose=list(start),goal_xy_m=goal,poses=candidate),budget=budget)
                        if checked['status']=='valid':return result(candidate,checked)
            for multiplier in (0.,-1.,1.,-.5,.5):
                next_k=multiplier/vehicle.min_radius;samples=ramp(current,k,next_k);end=samples[-1]
                next_cost=cost+.5*(1+.1*abs(multiplier))+.2*abs(next_k-k)
                if guide is not None:next_cost+=.5*guide_distance(end,guide)
                state=key(end,next_k)
                if next_cost>=best.get(state,math.inf)-1e-9:continue
                if free(samples,current):
                    best[state]=next_cost;nodes.append((end,next_k,index,samples))
                    heapq.heappush(queue,(next_cost+math.dist(end[:2],goal),next_cost,len(nodes)-1))
        return result()
    except ValueError as error:
        if str(error)!='VALIDATION_BUDGET_EXCEEDED':raise
        reason='SEARCH_BUDGET_EXCEEDED';return result()
