"""Expand parameterized vehicle source and derive matching controller geometry."""
import argparse
from dataclasses import asdict
import math
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import xacro

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
from vehicle_execution.control import Config


def expand(overrides, output_dir=None, position_tolerance=None, vehicle_model='demo'):
    if vehicle_model not in ('demo', 'limo'):
        raise ValueError('Unknown vehicle model')
    if vehicle_model=='limo':
        from limo_model import PARAMETERS
        if any(key in overrides and str(overrides[key])!=value for key,value in PARAMETERS.items()):
            raise ValueError('LIMO model geometry requires a separately reviewed profile')
        overrides=dict(PARAMETERS, **overrides)
    # Optional stricter execution/arrival criterion; no model or actuator edit.
    if position_tolerance is not None:
        if (isinstance(position_tolerance, bool) or not math.isfinite(position_tolerance)
                or not 0 < position_tolerance <= Config().position_tolerance):
            raise ValueError('Position tolerance must be positive and no looser than the default')
    for name, value in overrides.items():
        if name not in {'wheelbase', 'track', 'wheel_radius', 'wheel_width', 'body_mass',
                        'wheel_mass', 'knuckle_mass', 'max_steer', 'max_speed', 'max_accel'}:
            raise ValueError('Unknown Xacro parameter: ' + name)
        if not math.isfinite(float(value)) or float(value) <= 0:
            raise ValueError('Xacro parameters must be finite and positive: ' + name)
    source = root / 'description/vehicle.urdf.xacro'
    if output_dir is not None:
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        snapshot = output_dir / 'vehicle.urdf.xacro'
        snapshot.write_bytes(source.read_bytes())
        source = snapshot
    document = xacro.process_file(str(source), mappings=overrides)
    text = document.toxml()
    robot = ET.fromstring(text)
    if vehicle_model=='limo':
        from limo_model import configure_limo
        configure_limo(robot, root/'description/limo/meshes')
        text=ET.tostring(robot,encoding='unicode')
    plugin = robot.find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
    config = Config(wheelbase=float(plugin.findtext('wheel_base')),
                    max_steer=float(plugin.findtext('steering_limit')),
                    max_speed=float(plugin.findtext('max_velocity')),
                    max_accel=float(plugin.findtext('max_acceleration')),
                    timeout=120. if vehicle_model=='limo' else Config().timeout,
                    position_tolerance=Config().position_tolerance if position_tolerance is None else position_tolerance)
    for tag in ('wheel_radius', 'wheel_separation'):
        if float(plugin.findtext(tag)) <= 0:
            raise ValueError('Invalid geometry: ' + tag)
    if vehicle_model=='demo' and float(plugin.findtext('wheel_separation')) <= 0.2:
        raise ValueError('Track must exceed body width margin 0.2 m')
    if output_dir is None:
        robot_path, config_path, height_path = root / 'description/vehicle.urdf', root / 'simulation/control-config.json', root / 'simulation/spawn-height.txt'
    else:
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        robot_path, config_path, height_path = (output_dir / name for name in ('vehicle.urdf', 'control-config.json', 'spawn-height.txt'))
    robot_path.write_text(text, encoding='utf-8')
    config_path.write_text(json.dumps(asdict(config), indent=2), encoding='utf-8')
    height_path.write_text(str(float(plugin.findtext('wheel_radius')) + 0.005), encoding='utf-8')
    if vehicle_model=='limo':
        import hashlib
        assets=root/'description/limo'
        profile=dict(model='limo',upstream_commit='dcc5a8637f83236ed6778af86ad826e46a20cd92',
                     source='https://github.com/agilexrobotics/limo_ros2/tree/humble/limo_car',
                     geometry_basis='upstream simulation wheelbase/track/radius; adapted collision envelope',
                     inertia_basis='geometric box and cylinders; approximated, not measured hardware inertia',
                     total_mass_kg=4.8,action_timeout_sim_s=config.timeout,parameters=overrides,
                     files={str(path.relative_to(assets)):hashlib.sha256(path.read_bytes()).hexdigest()
                            for path in assets.rglob('*') if path.is_file()})
        (robot_path.parent/'model-profile.json').write_text(json.dumps(profile,indent=2),encoding='utf-8')
    return config


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('parameters', nargs='*', help='Xacro overrides: name:=value')
    parser.add_argument('--output-dir')
    parser.add_argument('--vehicle-model',choices=('demo','limo'),default='demo')
    parser.add_argument('--position-tolerance',type=float,help='Optional stricter arrival/braking radius in metres')
    args = parser.parse_args()
    expand(dict(value.split(':=', 1) for value in args.parameters), args.output_dir,args.position_tolerance,args.vehicle_model)
