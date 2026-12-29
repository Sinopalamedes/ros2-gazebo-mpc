"""Read-only, explicit deployment facts for the opt-in mathematical gateway."""
from dataclasses import asdict
import hashlib
import importlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


EXTENSION = 'p1-guarded-math-0.1'
MODULES = ('vehicle_execution', 'vehicle_execution.control_contract', 'vehicle_execution.control',
           'vehicle_execution.control.model', 'vehicle_execution.control.mpc', 'vehicle_execution.control.metrics',
           'vehicle_execution.execution', 'vehicle_execution.execution.engine', 'vehicle_execution.execution.api',
           'vehicle_execution.execution.deployment', 'vehicle_execution.execution.guarded')


def digest(value):
    encoded = json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=True, allow_nan=False)
    return hashlib.sha256(encoded.encode('utf-8')).hexdigest()


def request_digest(method, arguments):
    return digest([method, arguments])


def urdf_geometry(filename):
    path = Path(filename)
    try:
        model_bytes = path.read_bytes()
        root = ET.fromstring(model_bytes)
    except (OSError, ET.ParseError):
        raise ValueError('MODEL_REVIEW_REQUIRED') from None
    body = root.find("./link[@name='chassis']/collision")
    try:
        if ([float(x) for x in body.find('geometry/box').get('size').split()] != [1.4, .6, .2]
                and [float(x) for x in body.find('geometry/box').get('size').split()] != [1.4, .6000000000000001, .2]):
            raise ValueError()
        if [float(x) for x in body.find('origin').get('xyz').split()] != [.5, 0., .2]:
            raise ValueError()
        for side, y in [('left', .4), ('right', -.4)]:
            for end, x in [('rear', 0.), ('front', 1.)]:
                joint = root.find(f"./joint[@name='{end}_{side}_{'wheel' if end=='rear' else 'steer'}']/origin")
                wheel = root.find(f"./link[@name='{end}_{side}']/collision/geometry/cylinder")
                if ([float(v) for v in joint.get('xyz').split()] != [x, y, 0.]
                        or float(wheel.get('radius')) != .2 or float(wheel.get('length')) != .1):
                    raise ValueError()
    except (AttributeError, TypeError, ValueError):
        raise ValueError('MODEL_REVIEW_REQUIRED') from None
    return dict(model_sha256=hashlib.sha256(model_bytes).hexdigest(), front_m=1.21, rear_m=.21,
                half_width_m=.61, basis='static-urdf-conservative-wheel-swept-envelope',
                deployed_footprint_verified=False)


def deployment_profile(engine, model_path):
    from vehicle_execution.control import control
    if (engine.backend != 'development_plant' or engine.controller_name != 'baseline'
            or engine.controller is not control or engine.controller_settings):
        raise ValueError('UNSUPPORTED_GUARDED_BACKEND')
    geometry = urdf_geometry(model_path)
    if engine.config.wheelbase != 1.:
        raise ValueError('MODEL_CONFIG_MISMATCH')
    document = dict(extension_version=EXTENSION, contract_version='0.1', run_id=engine.run_id,
        episode_id=engine.episode_id, backend=engine.backend, control_config=asdict(engine.config),
        controller=dict(name=engine.controller_name, settings=engine.controller_settings),
        source_hashes={name: hashlib.sha256(Path(importlib.import_module(name).__file__).read_bytes()).hexdigest()
                       for name in MODULES},
        geometry=geometry, frame=dict(name='world', reference_point='rear_axle', position_unit='m',
                                     yaw_unit='rad', speed_unit='m/s'),
        reference=dict(mode='legacy_index', nominal_spacing_m=.1, minimum_points=2, maximum_points=2048,
                       forward_only=True, goal_yaw_constrained=False,
                       nominal_min_turning_radius_m=engine.config.wheelbase/math.tan(engine.config.max_steer)),
        environment=dict(map=None, status='provided-by-P2-not-discovered'),
        capabilities=dict(request_lookup=True, cancellation_fence=True, execution_lease=True,
                          scope='owned-mathematical-only', ros_execution_lease=False,
                          desired_speed=False, original_reference_retry=False),
        methods=['get_deployment_profile','open_session','get_session','renew_session','submit_path',
                 'lookup_request','fence_session'],
        lease=dict(minimum_s=.5, maximum_s=10., watchdog_period_s=.02, clock='P1-monotonic'),
        request_retention=dict(scope='process-episode', maximum_records=4096, eviction=False))
    return dict(extension_version=EXTENSION, run_id=engine.run_id, episode_id=engine.episode_id,
                profile_sha256=digest(document), document=document)
