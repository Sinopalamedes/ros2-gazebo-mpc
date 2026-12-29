"""Bounded forward Hybrid A* prototype; not Nav2/Smac or a complete planner.

Continuous constant-curvature primitives, discretized SE(2) duplicate keys,
Euclidean heuristic and a final arc to a position goal (yaw unconstrained).
Every returned route passes the independent existing interpolation checker.
Timeout/exhaustion means no candidate found within this search, not no solution.
"""
import heapq
import math
import time

from .geometry import Grid, Vehicle, ValidationBudget, collision, finite, pose, validate_candidate


def arc(start, curvature, length):
    """Sample at <= 10 cm, matching P1's current legacy-index assumption.

    This is a consumer compatibility profile, not a general wire guarantee.
    The independent checker still uses <= 5 cm conservative swept intervals.
    """
    count = max(1, math.ceil(length / .1))
    x, y, yaw = start
    result = []
    for i in range(1, count + 1):
        s = length * i / count
        turn = curvature * s
        if abs(curvature) < 1e-12:
            result.append((x + s * math.cos(yaw), y + s * math.sin(yaw), yaw))
        else:
            result.append((x + (math.sin(yaw + turn) - math.sin(yaw)) / curvature,
                           y - (math.cos(yaw + turn) - math.cos(yaw)) / curvature, yaw + turn))
    return result


def connector(start, goal, minimum_radius, maximum_distance=4.):
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    u, v = dx*c + dy*s, -dx*s + dy*c
    distance = math.hypot(u, v)
    if distance < 1e-6 or distance > maximum_distance or u <= 0:
        return None
    curvature = 2*v / distance**2
    turn = 2*math.atan2(v, u)
    if abs(curvature) > 1/minimum_radius + 1e-12 or abs(turn) > math.pi/2:
        return None
    length = distance if abs(curvature) < 1e-12 else turn/curvature
    samples = arc(start, curvature, length)
    samples[-1] = (float(goal[0]), float(goal[1]), samples[-1][2])
    return samples


def guide_distance(point, guide):
    best = math.inf
    for a,b in zip(guide,guide[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]; n=dx*dx+dy*dy
        t=0. if n==0 else max(0.,min(1.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/n))
        best=min(best,math.hypot(point[0]-a[0]-t*dx,point[1]-a[1]-t*dy))
    return best


def search(map_document, vehicle_document, start_pose, goal_xy_m, *, seconds=5., max_expansions=12000,
           guide=None, guide_limit_m=None):
    if not finite(seconds) or not 0 < seconds <= 10 or type(max_expansions) is not int or not 1 <= max_expansions <= 20000:
        raise ValueError('INVALID_SEARCH_BUDGET')
    if guide is not None:
        if (not isinstance(guide,list) or not 2<=len(guide)<=2048 or
                any(not isinstance(p,(list,tuple)) or len(p)!=2 or any(not finite(v) for v in p) for p in guide) or
                not finite(guide_limit_m) or not 0<guide_limit_m<=3.):
            raise ValueError('INVALID_SEARCH_GUIDE')
    elif guide_limit_m is not None:
        raise ValueError('INVALID_SEARCH_GUIDE')
    grid, vehicle = Grid.parse(map_document), Vehicle.parse(vehicle_document)
    start = pose(start_pose)
    if not isinstance(goal_xy_m, list) or len(goal_xy_m) != 2 or any(not finite(x) or abs(x)>1e6 for x in goal_xy_m):
        raise ValueError('INVALID_GOAL')
    began = time.monotonic()
    budget = ValidationBudget(seconds=seconds, samples=100000, cell_checks=10000000)
    nodes = [(start, None, [])]
    queue = [(math.dist(start[:2], goal_xy_m), 0., 0)]
    best = {}
    expanded = 0
    reason = 'SEARCH_EXHAUSTED'

    def key(p):
        return (round((p[0]-grid.origin[0])/.2), round((p[1]-grid.origin[1])/.2),
                round(p[2]/(math.pi/36)) % 72)

    def free(samples, previous):
        if guide is not None and any(guide_distance(p,guide)>guide_limit_m for p in samples):
            return False
        radius = math.hypot(max(vehicle.front, vehicle.rear)+vehicle.margin, vehicle.half_width+vehicle.margin)
        for p in samples:
            bound = math.dist(previous[:2], p[:2]) + radius*abs(p[2]-previous[2])
            if collision(grid, vehicle, previous, budget, extra=bound):
                return False
            previous = p
        return collision(grid, vehicle, samples[-1], budget) is None

    def result(poses=None, validation=None):
        return dict(schema_version='p2-search-result-0.1', status='found' if poses else 'not_found',
                    reason='CANDIDATE_VALIDATED' if poses else reason, poses=poses or [],
                    expanded=expanded, elapsed_s=time.monotonic()-began,
                    map_sha256=grid.sha256, vehicle_sha256=vehicle.sha256,
                    validation=validation, execution_authorized=False,
                    limits=dict(seconds=seconds, max_expansions=max_expansions),
                    algorithm='forward-hybrid-a-star-prototype', goal_yaw_constrained=False,
                    guide_limit_m=guide_limit_m, guide_constrained=guide is not None)
    try:
        invalid = collision(grid, vehicle, start, budget)
        if invalid:
            reason = 'INVALID_START_' + invalid
            return result()
        if guide is not None and guide_distance(start,guide)>guide_limit_m:
            reason='START_OUTSIDE_GUIDE_BAND'
            return result()
        best[key(start)] = 0.
        while queue:
            budget.check()
            if expanded >= max_expansions:
                reason = 'EXPANSION_LIMIT'
                break
            _, cost, index = heapq.heappop(queue)
            current, parent, samples = nodes[index]
            if cost > best.get(key(current), math.inf) + 1e-9:
                continue
            expanded += 1
            # An empty scene need not acquire extra curvature switches merely
            # because the goal is farther than the short search connector.
            # Only the start node gets this bounded (<=20m) direct attempt;
            # failed collision/geometry checks still fall back to the search.
            tail = connector(current, goal_xy_m, vehicle.min_radius,
                             maximum_distance=20. if index == 0 else 4.)
            if tail and free(tail, current):
                chunks = [tail]
                cursor = index
                while nodes[cursor][1] is not None:
                    chunks.append(nodes[cursor][2])
                    cursor = nodes[cursor][1]
                candidate = [list(start)] + [list(p) for chunk in reversed(chunks) for p in chunk]
                if len(candidate) <= 2048:
                    document = dict(schema_version='p2-path-check-0.1', map=map_document, vehicle=vehicle_document,
                                    start_pose=list(start), goal_xy_m=goal_xy_m, poses=candidate)
                    # Same hard deadline and resource counters cover search and final check.
                    validation = validate_candidate(document, budget=budget)
                    if validation['status'] == 'valid':
                        return result(candidate, validation)
            for multiplier in (0., -1., 1., -.5, .5):
                samples = arc(current, multiplier/vehicle.min_radius, .5)
                end = samples[-1]
                next_cost = cost + .5*(1+.1*abs(multiplier))
                if guide is not None:
                    next_cost += .5*guide_distance(end,guide)
                k = key(end)
                if next_cost >= best.get(k, math.inf) - 1e-9:
                    continue
                if free(samples, current):
                    best[k] = next_cost
                    nodes.append((end, index, samples))
                    heapq.heappush(queue, (next_cost+math.dist(end[:2],goal_xy_m), next_cost, len(nodes)-1))
        return result()
    except ValueError as error:
        if str(error) != 'VALIDATION_BUDGET_EXCEEDED':
            raise
        reason = 'SEARCH_BUDGET_EXCEEDED'
        return result()
