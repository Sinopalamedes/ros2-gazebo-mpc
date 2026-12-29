"""Bounded mission-order/relay alternatives. Best means shortest among found candidates."""
import itertools
import math
import time
from uuid import uuid4

from .search import search


def candidates(grid, vehicle, start, targets, requested, *, optimize=False, relay=False, seconds=10.):
    if (not requested or len(requested)>3 or len(set(requested))!=len(requested)
            or any(point not in targets for point in requested)):
        raise ValueError('INVALID_MISSION_POINTS')
    orders = list(itertools.permutations(requested)) if optimize else [tuple(requested)]
    if relay and 'C' in targets and 'C' not in requested:
        orders += [('C',)+order for order in orders]
    deadline = time.monotonic()+seconds; rows=[]
    for order in orders[:12]:
        pose=list(start); poses=[list(start)]; length=0.; reason=None; segments=[]
        for point in order:
            remaining=deadline-time.monotonic()
            if remaining<=.01:reason='MISSION_PLAN_BUDGET';break
            if math.dist(pose[:2],targets[point])<.1:
                segments.append(dict(point=point,already_here=True));continue
            plan=search(grid,vehicle,pose,targets[point],seconds=min(1.5,remaining))
            segments.append(dict(point=point,status=plan['status'],reason=plan['reason']))
            if plan['status']!='found':reason=plan['reason'];break
            length+=sum(math.dist(a[:2],b[:2]) for a,b in zip(plan['poses'],plan['poses'][1:]))
            poses.extend(plan['poses'][1:]);pose=list(plan['poses'][-1])
        rows.append(dict(id=uuid4().hex,order=list(order),feasible=reason is None,reason=reason or 'GEOMETRY_VALIDATED',
                         length_m=length if reason is None else None,poses=poses,segments=segments))
    found=[row for row in rows if row['feasible']]
    best=min(found,key=lambda row:row['length_m'])['id'] if found else None
    return dict(candidates=rows,recommended=best,criterion='shortest found feasible candidate; not globally optimal',
                requested=list(requested),start_pose=list(start),planning_only=True)
