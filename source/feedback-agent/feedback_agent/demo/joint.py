"""P2-led, owned P1 math/HTTP experiment. No connection to existing simulators.

Run from the P2 directory: python -m feedback_agent.demo.joint --output reports/my-run
Synthetic map, URDF-derived conservative envelope, unchanged P1 controller.
"""
import argparse
from copy import deepcopy
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from .backend import P1Host, P1_SOURCE
from ..decision.baseline import run_baseline, SupervisorConfig
from ..domain.budget import Budget
from ..domain.tasks import Task
from ..planning.geometry import Grid, Vehicle, ValidationBudget, collision
from ..planning.reference import ReferenceCatalog
from ..planning.search import search


def scenario(name):
    if name not in ('curve', 'obstacle', 'blocked', 'tight'):
        raise ValueError('INVALID_JOINT_SCENARIO')
    cells = [[0]*64 for _ in range(48)]
    # World [-3,13] x [-5,7]; synthetic occupancy, not a Gazebo world export.
    if name in ('obstacle', 'tight'):
        for j in range(20 if name == 'obstacle' else 18, 25 if name == 'obstacle' else 23):
            for i in range(32 if name == 'obstacle' else 24, 36 if name == 'obstacle' else 28):
                cells[j][i] = 1
    if name == 'blocked':
        for row in cells:
            row[28] = 1
    return dict(schema_version='p2-grid-0.1', map_id='synthetic-joint-'+name,
                revision='1', frame_id='world', resolution_m=.25, origin_xy_m=[-3.,-5.], cells=cells)


def geometry_from_urdf(path, config):
    """Reject geometry drift rather than silently reusing this specific envelope.

    Current chassis: center .5, box 1.4 x .6. Wheel centers x=0/1,
    y=+/-.4; enclosing planar wheel disk sqrt(.2**2+.05**2) covers
    all steering angles, hence front 1.21/rear .21/half width .61.
    This is a conservative static derivation, not deployed footprint discovery.
    """
    root = ET.parse(path).getroot()
    if root.get('name')=='limo':
        plugin=root.find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
        wheelbase=float(plugin.findtext('wheel_base'));track=float(plugin.findtext('wheel_separation'))
        radius=float(plugin.findtext('wheel_radius'))
        if abs(wheelbase-config.wheelbase)>1e-9 or abs(float(plugin.findtext('steering_limit'))-config.max_steer)>1e-9:
            raise ValueError('URDF_CONTROL_GEOMETRY_MISMATCH')
        box=root.find("link[@name='chassis']/collision/geometry/box")
        length,width,_=[float(v) for v in box.get('size').split()]
        if (wheelbase,track,radius)!=(.2,.14,.045) or (length,width)!=(.322,.18):
            raise ValueError('URDF_GEOMETRY_REVIEW_REQUIRED')
        swept=math.hypot(radius,.045/2)
        return dict(schema_version='p2-vehicle-geometry-0.1',profile_id='limo-harmonic',revision='1',
                    frame_id='world',reference_point='rear_axle',front_m=max(.1+length/2,wheelbase+swept),
                    rear_m=max(length/2-.1,swept),half_width_m=max(width/2,track/2+swept),
                    tracking_margin_m=.05,minimum_turning_radius_m=wheelbase/math.tan(config.max_steer),
                    source='expanded LIMO URDF collision and swept wheels; official simulation geometry, approximated mass/inertia')
    box = root.find("./link[@name='chassis']/collision")
    if box is None or box.find('geometry/box').get('size').split()[:2] != ['1.4','0.6000000000000001']:
        raise ValueError('URDF_GEOMETRY_REVIEW_REQUIRED')
    if box.find('origin').get('xyz') != '0.5 0 0.2':
        raise ValueError('URDF_GEOMETRY_REVIEW_REQUIRED')
    for side, y in (('left', '0.4'), ('right', '-0.4')):
        for end, x in (('rear','0'), ('front','1.0')):
            joint = root.find(f"./joint[@name='{end}_{side}_{'wheel' if end == 'rear' else 'steer'}']/origin")
            cylinder = root.find(f"./link[@name='{end}_{side}']/collision/geometry/cylinder")
            if joint is None or cylinder is None or joint.get('xyz') != f'{x} {y} 0' or cylinder.attrib != {'length':'0.1','radius':'0.2'}:
                raise ValueError('URDF_GEOMETRY_REVIEW_REQUIRED')
    return dict(schema_version='p2-vehicle-geometry-0.1',profile_id='reviewed-p1-urdf-envelope',revision='1',
                frame_id='world',reference_point='rear_axle',front_m=1.21,rear_m=.21,half_width_m=.61,
                tracking_margin_m=.25,minimum_turning_radius_m=max(2.5,config.wheelbase/math.tan(config.max_steer)),
                source='vehicle-execution/description/vehicle.urdf; conservative wheel swept envelope; mathematical config; not deployed Gazebo verification')


def metrics(observations, poses, map_document, vehicle_document):
    if not observations:
        return dict(samples=0, tracking_rms_m=None, tracking_max_m=None, footprint_replay='missing')
    errors = []
    for row in observations:
        v = row['vehicle_state'];p = (v['x_m'],v['y_m'])
        distances = []
        for a,b in zip(poses,poses[1:]):
            dx,dy=b[0]-a[0],b[1]-a[1]
            t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
            distances.append(math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy))
        errors.append(min(distances))
    physical = deepcopy(vehicle_document);physical['tracking_margin_m']=0.
    grid,vehicle=Grid.parse(map_document),Vehicle.parse(physical)
    budget=ValidationBudget(seconds=10)
    reason=None;previous=None
    try:
        for row in observations:
            state=row['vehicle_state'];p=tuple(state[k] for k in ('x_m','y_m','yaw_rad'))
            if previous is not None:
                radius=math.hypot(vehicle.front,vehicle.half_width)
                bound=math.dist(previous[:2],p[:2])+radius*abs(math.remainder(p[2]-previous[2],2*math.pi))
                reason=collision(grid,vehicle,previous,budget,extra=bound)
                if reason:break
            previous=p
        if reason is None:reason=collision(grid,vehicle,previous,budget)
    except ValueError as error:
        reason=str(error)
    return dict(samples=len(errors),tracking_rms_m=math.sqrt(sum(e*e for e in errors)/len(errors)),
                tracking_max_m=max(errors),sim_duration_s=observations[-1]['sim_time_s']-observations[0]['sim_time_s'],
                footprint_replay='clear' if reason is None else reason,
                metric_scope='all retained math tick observations vs full planned polyline; conservative interpolation replay, not physical collision simulation')


def run(output, name='curve'):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    def save(name,value):
        (output/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    host=None;result=None;world=None
    started=time.monotonic()
    try:
        # Host is owned, stationary and unchanged; publish no route until checked.
        references=ReferenceCatalog({'A':[[0.,0.],[1.,0.]]})
        host=P1Host(targets={'A':[8.,3.]},references=references,speedup=2.,protected=True)
        profile=host.profile()
        package=Path(__file__).resolve().parents[1]
        profile['p2_source_sha256']={str(p.relative_to(package)):hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in sorted(package.rglob('*.py'))}
        profile['reference_sampling_profile']='P1 Python default legacy_index; nominal 0.1 m spacing; not a wire guarantee'
        profile['experiment_id']=output.name
        save('profile.json',profile)
        observation=host.environment.observe(host.environment.episode_id)
        state=observation['vehicle_state'];start=[state[k] for k in ('x_m','y_m','yaw_rad')]
        urdf=P1_SOURCE.parent/'description/vehicle.urdf'
        vehicle=geometry_from_urdf(urdf,host.engine.config)
        deployed=host.session_client.profile['document']['geometry']
        if (any(vehicle[k]!=deployed[k] for k in ('front_m','rear_m','half_width_m'))
                or hashlib.sha256(urdf.read_bytes()).hexdigest()!=deployed['model_sha256']):
            raise ValueError('PROFILE_MISMATCH')
        grid=scenario(name)
        inputs=dict(map=grid,vehicle=vehicle,start_pose=start,goal_xy_m=[8.,3.],scenario=name,
                    urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),
                    observation=observation,config=asdict(host.engine.config))
        save('inputs.json',inputs)
        plan=search(grid,vehicle,start,inputs['goal_xy_m']);save('plan.json',plan)
        if plan['status']!='found':
            result=dict(state='not_started',reason=plan['reason'],motion_submitted=False)
        else:
            # Snapshot/versioned map and geometry belong to this isolated run only.
            host.environment.references=ReferenceCatalog({'A':[p[:2] for p in plan['poses']]})
            with (output/'trace.jsonl').open('x',encoding='utf-8') as stream:
                result=run_baseline(Task('joint-'+name,('A',)),host.environment,
                    Budget(steps=10000,calls=10,seconds=90,recoveries=0),
                    config=SupervisorConfig(io_timeout_s=3,cleanup_timeout_s=4,poll_interval_s=.05),
                    journal=stream,state_snapshot=host.state_snapshot,recovery=False)
            result['motion_submitted']=any(e.get('tool')=='navigate_to' and e.get('event')=='intent' for e in result.get('trace',[]))
        world=host.snapshot();save('observations.json',world['observations'])
        if plan['status']=='found':
            save('metrics.json',metrics(world['observations'],plan['poses'],grid,vehicle))
        save('final-world.json',{k:v for k,v in world.items() if k not in ('observations','trajectory')})
    except Exception as error:
        result=dict(state='experiment_error',reason=type(error).__name__,detail=str(error))
        raise
    finally:
        if host is not None:
            host.close()
            result=result or dict(state='experiment_error')
            result['io_workers_after_close']=host.io_snapshot()
            result['collector_after_close']=host.state_snapshot()
            result['session_after_close']=host.session_client.snapshot() if host.session_client else None
            result['p1_guard_after_close']=host.facade.guard_snapshot() if host.session_client else None
            result['math_worker_alive_after_close']=host._thread.is_alive()
        if result is not None:
            result['wall_elapsed_s']=time.monotonic()-started
            result['scope']='owned mathematical P1 over actual HTTP; baseline control law/config plus opt-in session interlock; no ROS/Gazebo; synthetic static map'
            save('result.json',result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--scenario',choices=('curve','obstacle','blocked','tight'),default='curve')
    args=parser.parse_args()
    result=run(args.output,args.scenario)
    print(json.dumps({k:result.get(k) for k in ('state','reason','stop_verified','wall_elapsed_s')},ensure_ascii=False))
    return 0 if result['state']=='completed' else 1


if __name__=='__main__':
    raise SystemExit(main())
