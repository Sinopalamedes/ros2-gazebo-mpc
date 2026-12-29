"""Local in-process planning receipt checks; not a remote authorization API."""
import hashlib
import json
import math
from vehicle_execution.control_contract import validate_path


def planned_path(plan,original,state,map_digest):
    if not isinstance(map_digest,str) or len(map_digest)!=64 or plan.get('map_identity')!=map_digest:
        raise ValueError('P2_MAP_IDENTITY_MISMATCH')
    global_points=[list(p) for p in validate_path(plan['global_plan']['poses'])]
    identity=hashlib.sha256(json.dumps(dict(map=map_digest,points=global_points),sort_keys=True,
                                      separators=(',',':'),allow_nan=False).encode()).hexdigest()
    local=plan['local_plan']
    if plan.get('global_route_sha256')!=identity or local.get('global_route_sha256')!=identity:
        raise ValueError('P2_GLOBAL_LOCAL_BINDING_MISMATCH')
    if not plan.get('execution_ready') or local.get('validation',{}).get('status')!='valid':
        raise ValueError('P2_LOCAL_NOT_VALIDATED')
    points=[list(p) for p in validate_path([p[:2] for p in local['poses']])]
    if math.dist(points[0],[state['x_m'],state['y_m']])>.001 or math.dist(points[-1],original[-1])>1e-6:
        raise ValueError('P2_REFERENCE_ENDPOINT_MISMATCH')
    return points
