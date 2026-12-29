"""One bounded soft-penalty grid route alternative; never an execution permit."""
import math
import time

from .geometry import Grid,digest,finite
from .road_network import grid_network,route
from .search import guide_distance


def alternative_route(grid,start,goal,previous,*,seconds=2.):
    if not finite(seconds) or not 0<seconds<=2.:raise ValueError('INVALID_ALTERNATIVE_BUDGET')
    if (not isinstance(previous,list) or not 2<=len(previous)<=2048 or
            any(not isinstance(p,(list,tuple)) or len(p)!=2 or any(not finite(v) for v in p) for p in previous)):
        raise ValueError('INVALID_ALTERNATIVE_GUIDE')
    Grid.parse(grid)
    began=time.monotonic()
    failure=dict(status='not_found',reason='GLOBAL_DIVERSITY_BUDGET',poses=[],execution_authorized=False)
    def remaining():return seconds-(time.monotonic()-began)
    if remaining()<=0:return failure
    graph=grid_network(grid)
    for index,edge in enumerate(graph['edges']):
        if index%64==0 and remaining()<=0:return failure
        a,b=graph['nodes'][edge['u']],graph['nodes'][edge['v']]
        distance=guide_distance([(a[0]+b[0])/2,(a[1]+b[1])/2],previous)
        # Nonnegative reuse cost, no occupied cell is opened and no local band is widened.
        edge['cost_m']*=1.+4.*max(0.,1.-distance/.75)
    budget=remaining()
    if budget<=0:return failure
    result=route(graph,start,goal,seconds=budget,snap_limit_m=grid['resolution_m'])
    result.update(algorithm='clearance_astar',search_cost=result.get('length_m'),
                  avoided_guide_sha256=digest(previous),diversity_band_m=.75,
                  diversity_penalty_weight=4.,elapsed_s=time.monotonic()-began)
    if result['status']=='found':
        result['length_m']=sum(math.dist(a,b) for a,b in zip(result['poses'],result['poses'][1:]))
        if result['poses']==previous:result.update(status='not_found',reason='NO_DISTINCT_GLOBAL_ROUTE',poses=[])
    return result
