"""Freeze the actual owned mathematical plant; no invented discovery API."""
from copy import deepcopy
import hashlib
import json
import math

from .protocol import ExecutionError


def freeze_math_profile(run_id, episode_id, config, targets, source_hashes, *, protected_profile=None):
    required = ('dt', 'wheelbase', 'max_steer', 'max_speed', 'max_accel', 'stop_speed',
                'position_tolerance', 'dwell', 'observation_max_age')
    try:
        if (not all(isinstance(x, str) and x for x in (run_id, episode_id))
                or any(type(config[k]) not in (int, float) or not math.isfinite(config[k])
                       or config[k] <= 0 for k in required)
                or config['max_steer'] >= math.pi/2 or not targets or not source_hashes):
            raise ValueError()
        for key, point in targets.items():
            if (not isinstance(key, str) or not key or not isinstance(point, (list, tuple)) or len(point) != 2
                    or any(type(v) not in (int,float) or not math.isfinite(v) for v in point)):
                raise ValueError()
        if any(not isinstance(k,str) or not isinstance(v,str) or len(v)!=64
               or any(c not in '0123456789abcdef' for c in v) for k,v in source_hashes.items()):
            raise ValueError()
        document = dict(schema_version='p2-execution-profile-0.1', contract_version='0.1',
                        run_id=run_id, episode_id=episode_id, backend='owned-p1-mathematical',
                        frame=dict(name='world', reference_point='rear_axle', position_unit='m',
                                   yaw_unit='rad', speed_unit='m/s'),
                        control_config=deepcopy(config), targets=deepcopy(targets),
                        source_hashes=deepcopy(source_hashes),
                        geometry=dict(wheelbase_m=config['wheelbase'],
                                      nominal_min_turning_radius_m=config['wheelbase']/math.tan(config['max_steer']),
                                      radius_basis='kinematic bicycle, not measured tracking feasibility',
                                      footprint=None, footprint_status='unknown'),
                        environment=dict(map=None, map_status='unknown', obstacles=None),
                        capabilities=dict(follow_path=True, original_reference_retry=True,
                                          reverse=False, general_path_search=False,
                                          request_lookup=False, cancellation_fence=False,
                                          execution_lease=False),
                        operating_mode='supervised-local-math-only')
        if protected_profile is not None:
            deployed=protected_profile['document']
            encoded_deployed=json.dumps(deployed,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode('utf-8')
            if (protected_profile['profile_sha256']!=hashlib.sha256(encoded_deployed).hexdigest()
                    or deployed['run_id']!=run_id or deployed['episode_id']!=episode_id
                    or deployed['control_config']!=config or deployed['source_hashes']!=source_hashes
                    or deployed['capabilities']['scope']!='owned-mathematical-only'):
                raise ValueError()
            document['extension_profile_sha256']=protected_profile['profile_sha256']
            document['capabilities'].update(request_lookup=True,cancellation_fence=True,execution_lease=True,
                                            original_reference_retry=False,ros_execution_lease=False)
            document['geometry'].update(footprint=deepcopy(deployed['geometry']),footprint_status='static-urdf-derived-not-deployed-verified')
            document['operating_mode']='guarded-local-math-only'
        encoded=json.dumps(document,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
    except (KeyError,TypeError,ValueError,OverflowError):
        raise ExecutionError('INVALID_EXECUTION_PROFILE') from None
    return dict(json.loads(encoded), profile_sha256=hashlib.sha256(encoded).hexdigest())


def verify_math_profile(frozen, run_id, episode_id, config, targets, source_hashes, *, protected_profile=None):
    current=freeze_math_profile(run_id,episode_id,config,targets,source_hashes,protected_profile=protected_profile)
    if current != frozen:
        raise ExecutionError('PROFILE_MISMATCH')
