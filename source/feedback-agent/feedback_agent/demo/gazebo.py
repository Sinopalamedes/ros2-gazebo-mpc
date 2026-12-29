"""Owned Gazebo entry for fixed regression scenarios; Linux/WSL only.

Uses legacy HTTP and the maintained P1 launcher, with optional GUI. It never
connects to an existing simulator or claims mathematical session protection.
"""
import argparse
import math
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

P2=Path(__file__).resolve().parents[2]
P1=P2.parent/'vehicle-execution'
sys.path.insert(0,str(P2))
from feedback_agent.demo.joint import geometry_from_urdf, scenario, metrics
from feedback_agent.execution.p1 import P1Adapter
from feedback_agent.execution.process_transport import ProcessTransport
from feedback_agent.execution.transport import HttpTransport
from feedback_agent.execution.protocol import ExecutionError
from feedback_agent.planning.search import search
from feedback_agent.planning.reference import ReferenceCatalog
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.domain.budget import Budget
from feedback_agent.domain.tasks import Task
from feedback_agent.state import ObservationMonitor
sys.path.insert(0,str(P1/'src'))
from vehicle_execution.control import Config


def prepare_case_path(grid, vehicle, start, goal, case):
    """Explicit navigation experiments; legacy fixed suites retain their old planner."""
    if 'navigation_selection' not in case:
        return search(grid,vehicle,start,goal)
    from feedback_agent.planning.navigation import plan
    navigation=plan(grid,vehicle,start,goal,case['navigation_selection'])
    local=navigation.get('local_plan') or dict(poses=[])
    return dict(local,status=navigation['status'],reason=navigation['reason'],navigation=navigation)


def run_case(output, case, *, domain=146, gui=False, rviz_config=None, hooks=None, targets=None, road_scene_bundle=None):
    from .gazebo_scenarios import world_map, assess, open_transports
    goal=case["goal_xy_m"]
    if os.name!='posix':raise ValueError('LINUX_WSL_REQUIRED')
    if rviz_config is not None and (not gui or not Path(rviz_config).is_file()):
        raise ValueError('RVIZ_CONFIG_REQUIRES_GUI_AND_EXISTING_FILE')
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    def save(name,value):
        (output/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    clients=[];monitor=None;launch=None;runtime=None;launch_id=None;result=None;provider_run=None
    profile=None;plan=None;grid=None;vehicle=None
    dynamic=True;strict=True
    cfg=Config();vehicle=geometry_from_urdf(P1/'description/vehicle.urdf',cfg)
    # Registry seeds only the named goal; serve mode never executes it automatically.
    registry=targets or {'A':goal}
    save('bootstrap-routes.json',dict(frame_id='world',routes={key:[[0.,0.],value] for key,value in registry.items()},
                                    scope='goal registry only; not an executed or validated path'))
    save('scenario.json',case)
    if road_scene_bundle is not None:
        from ..planning.lab import FAMILIES
        laboratory=case['world'] in ('lab-'+family for family in FAMILIES)
        if (not case['world'].startswith('karlsruhe-road') and not laboratory
                or laboratory and road_scene_bundle.get('experiment',{}).get('family')!=case['world'][4:]):
            raise ValueError('ROAD_SCENE_WORLD_MISMATCH')
        save('road-scene.json',road_scene_bundle)
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.1',0));port=reservation.getsockname()[1]
    environment=os.environ.copy()
    for name in ('VEHICLE_CONTROLLER_CONFIG','VEHICLE_STEP_SIZE','RMW_FASTRTPS_PUBLICATION_MODE','RMW_FASTRTPS_USE_QOS_FROM_XML',
                 'FASTDDS_BUILTIN_TRANSPORTS','FASTDDS_DEFAULT_PROFILES_FILE','FASTRTPS_DEFAULT_PROFILES_FILE'):
        environment.pop(name,None)
    environment.update(ROS_DOMAIN_ID=str(domain),RMW_IMPLEMENTATION='rmw_fastrtps_cpp',VEHICLE_PYTHON=sys.executable,
                       VEHICLE_STEP_SIZE=str(case['step_size_s']))
    controller=case.get('controller','baseline')
    if controller not in ('baseline','stanley'):raise ValueError('INVALID_CONTROLLER')
    command=['bash',str(P1/'scripts/run_gazebo.sh'),'--controller',controller,'--mpc-node','python','--mpc-core','python',
             '--guard','python','--xacro','max_speed:=1.0','--routes',str(output/'bootstrap-routes.json'),
             '--target','A','--serve','--port',str(port),'--output',str(output/'p1-runs')]
    if dynamic:command.extend(['--controller-config',str(P1/'configs/baseline-envelope-pose.json')])
    if case.get('vehicle_model')=='limo':
        command.extend(['--vehicle-model','limo'])
    if strict:command.extend(['--position-tolerance','0.1'])
    if case['world']=='barrier':command.append('--world-blocked')
    if case['world']=='route-obstacle':command.append('--world-route-obstacle')
    if road_scene_bundle is not None:command.extend(['--road-scene',str(output/'road-scene.json')])
    if case.get('spawn_pose') is not None:command.extend(['--spawn-pose',*[str(v) for v in case['spawn_pose']]])
    if gui:command.extend(['--gui','--rviz'])
    if rviz_config is not None:command.extend(['--rviz-config',str(Path(rviz_config).resolve())])
    save('launch-command.json',dict(arguments=command,ros_domain_id=domain,port=port,mode='legacy-supervised-owned',
                                   guarded_ros_lease=False))
    try:
        with (output/'launch.log').open('x',encoding='utf-8') as stream:
            launch=subprocess.Popen(command,stdout=stream,stderr=subprocess.STDOUT,env=environment,start_new_session=True)
        if getattr(hooks,'provider_only',False):hooks.launch=launch
        ready_deadline=time.monotonic()+75
        direct=HttpTransport(f'http://127.0.0.1:{port}',timeout_s=1.)
        observation=None;identity=None
        while time.monotonic()<ready_deadline:
            if hooks is not None and getattr(hooks,'stopping',None) is not None and hooks.stopping.is_set():
                raise ValueError('PROVIDER_STOP_REQUESTED')
            if launch.poll() is not None:raise ValueError('OWNED_LAUNCH_EXITED_BEFORE_READY')
            lines=(output/'launch.log').read_text(encoding='utf-8',errors='replace').splitlines()
            for line in lines:
                if line.startswith('LAUNCH_ID='):launch_id=line.split('=',1)[1]
                if line.startswith('RUNTIME_DIR='):runtime=Path(line.split('=',1)[1]).resolve()
            if runtime is not None:
                if (not runtime.is_relative_to((P1/'runs/instances').resolve()) or runtime.name!=launch_id
                        or not re.fullmatch(r'launch-[A-Za-z0-9]+',launch_id or '')):
                    raise ValueError('LAUNCH_OWNERSHIP_MISMATCH')
                try:
                    identity=direct.health()
                    if not re.fullmatch(r'[0-9a-f]{32}',identity.get('run_id','')):
                        raise ValueError('INVALID_RUN_ID')
                    provider_run=output/'p1-runs'/identity['run_id']
                    observation=direct('observe',dict(episode_id=identity['episode_id']))
                    manifest=provider_run/'manifest.json'
                    if (identity.get('backend')=='gazebo_odometry_publisher' and manifest.exists()
                            and json.loads(manifest.read_text())['run_id']==identity['run_id']
                            and observation.get('validity')=='valid'):
                        break
                except (OSError,ValueError,KeyError,ExecutionError):pass
            time.sleep(.2)
        else:raise ValueError('ROS_STARTUP_DEADLINE')
        world=runtime/'world.sdf'
        road_check=None
        if road_scene_bundle is None:
            grid=world_map(world,case)
        else:
            from ..planning.road_scene import verify_world
            from ..planning.geometry import digest
            copied=json.loads((runtime/'road-scene.json').read_text())
            if digest(copied)!=digest(road_scene_bundle):raise ValueError('ROAD_SCENE_COPY_MISMATCH')
            road_check=verify_world(copied,world,case['step_size_s'])
            grid=copied['local_grid']
        cfg=Config(**json.loads((runtime/'control-config.json').read_text()))
        vehicle=geometry_from_urdf(runtime/'vehicle.urdf',cfg)
        start=[observation['vehicle_state'][k] for k in ('x_m','y_m','yaw_rad')]
        if road_scene_bundle is not None or case.get('spawn_pose') is not None:
            expected=case.get('spawn_pose') or road_scene_bundle['start_pose']
            if math.dist(start[:2],expected[:2])>.05 or abs(math.remainder(start[2]-expected[2],2*math.pi))>.05:
                raise ValueError('SCENE_SPAWN_MISMATCH')
        profile=dict(case=case["id"],controller_settings=json.loads((runtime/'controller-settings.json').read_text()) if dynamic else {},run_id=identity['run_id'],episode_id=identity['episode_id'],runtime_dir=str(runtime),launch_id=launch_id,
            backend=identity['backend'],contract_version='0.1',protected_session=False,ros_execution_lease=False,
            config=asdict(cfg),model_sha256=hashlib.sha256((runtime/'vehicle.urdf').read_bytes()).hexdigest(),
            world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
            p1_sources={str(p.relative_to(P1)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((P1/'src').rglob('*.py'))},
            p2_sources={str(p.relative_to(P2)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((P2/'feedback_agent').rglob('*.py'))},
            launcher_sha256=hashlib.sha256((P1/'scripts/run_gazebo.sh').read_bytes()).hexdigest(),
            frame='world/rear_axle',map_basis='reviewed generated ground/barrier geometry, cropped to planning extent; not sensor map',
            control_mode='explicit baseline-envelope-pose / arc_length / first_order / target_hold / braking_envelope / heading_weight=1',
            platform=dict(python=sys.version,uname=list(os.uname())),
            environment={k:environment.get(k) for k in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','VEHICLE_STEP_SIZE')},
            scenario_sha256=hashlib.sha256(json.dumps(case,sort_keys=True).encode()).hexdigest())
        save('profile.json',profile)
        if road_check:
            profile.update(road_scene=road_check,map_basis='same-source lane corridor and P1 generated road geometry; known static, no sensor perception')
            save('profile.json',profile)
        obstacles=[]
        if case['world']=='route-obstacle':
            obstacles=[json.loads((P2.parent/'scenarios/route-obstacle.json').read_text())]
        if road_scene_bundle is not None:obstacles=road_scene_bundle['obstacles']
        save('inputs.json',dict(map=grid,vehicle=vehicle,start_pose=start,goal_xy_m=goal,observation=observation,
                               known_obstacles=obstacles,road_scene=road_scene_bundle))
        provider_only=getattr(hooks,'provider_only',False)
        plan=dict(status='hosting_only',poses=[]) if provider_only else prepare_case_path(grid,vehicle,start,goal,case)
        save('plan.json',plan)
        if plan['status']!='found' and not provider_only:
            # Verify advancing, fresh stationary feedback without issuing any motion.
            samples=[observation];deadline=time.monotonic()+3
            while time.monotonic()<deadline:
                row=direct('observe',dict(episode_id=identity['episode_id']))
                if row['observation_id']!=samples[-1]['observation_id']:samples.append(row)
                if row['sim_time_s']-samples[0]['sim_time_s']>=cfg.dwell:break
                time.sleep(.05)
            save('stationary-observations.json',samples)
            stopped=(samples[-1]['sim_time_s']-samples[0]['sim_time_s']>=cfg.dwell
                     and all(r['validity']=='valid' and abs(r['vehicle_state']['speed_mps'])<=cfg.stop_speed
                             and r['run_id']==identity['run_id'] and r['episode_id']==identity['episode_id'] for r in samples))
            result=dict(state='not_started',reason=plan['reason'],motion_submitted=False,stop_verified=stopped)
            return result
        from feedback_agent.planning.geometry import validate_candidate
        if not provider_only:
            checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,start_pose=start,goal_xy_m=goal,poses=plan['poses']))
            save('route-check.json',checked)
            if checked['status']!='valid':raise ValueError('FROZEN_PATH_INVALID')

        clients=open_transports(direct.base_url,identity,ProcessTransport)
        save('channels-ready.json',dict(identity=identity,channels=[c.snapshot() for c in clients]))
        adapter=P1Adapter(clients[0],ReferenceCatalog({'A':[[0.,0.],goal] if provider_only else [p[:2] for p in plan['poses']]}),
            identity=identity,cleanup_transport=clients[1],stop_timeout_s=3,poll_interval_s=.03,
            stop_speed=cfg.stop_speed,stop_dwell_s=cfg.dwell,desired_speed_mps=case.get('desired_speed_mps'))
        reader=P1Adapter(clients[2],identity=identity)
        monitor=ObservationMonitor(lambda:reader.observe(reader.episode_id),reader.run_id,reader.episode_id)
        monitor.start();monitor.wait_initial(2.2)
        if hooks is not None:
            hooks.ready(adapter,identity,output)
            fresh=reader.observe(reader.episode_id)
            state=fresh['vehicle_state']
            if not getattr(hooks,'provider_only',False) and (fresh['validity']!='valid' or math.dist(start[:2],[state['x_m'],state['y_m']])>.02
                    or abs(math.remainder(state['yaw_rad']-start[2],2*math.pi))>.02):
                raise ValueError('START_CHANGED_BEFORE_DISPATCH')
        if hooks is not None and getattr(hooks,'provider_only',False):
            result=hooks.execute(adapter,monitor)
        else:
            with (output/'trace.jsonl').open('x',encoding='utf-8') as stream:
                result=run_baseline(Task('gazebo-'+case['id'],('A',)),adapter,
                    Budget(seconds=90,steps=10000,calls=10,recoveries=0),
                    config=SupervisorConfig(io_timeout_s=3,cleanup_timeout_s=5,poll_interval_s=.05),
                    journal=stream if hooks is None else hooks.journal(stream),state_snapshot=monitor.snapshot,recovery=False)
        result['motion_submitted']=any(e.get('event')=='intent' and e.get('tool')=='navigate_to' for e in result.get('trace',[]))
        save('task-result.json',result)
        if hooks is not None:hooks.finished(result)
        try:save('last-observation.json',adapter.cleanup_observe(adapter.episode_id))
        except ExecutionError as error:save('post-run-observation-error.json',dict(error=str(error)))
    except Exception as error:
        result=dict(state='experiment_error',reason=type(error).__name__,detail=str(error),stop_verified=False)
    finally:
        if hooks is not None:
            try:hooks.close()
            except Exception as error:save('visualization-close-error.json',dict(error=str(error)))
        if monitor is not None:monitor.close()
        for client in clients:client.close()
        if launch is not None and launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:launch.wait(timeout=15)
            except subprocess.TimeoutExpired:
                launch.kill();launch.wait(timeout=3)
                if launch_id is not None:
                    cleanup=subprocess.run([sys.executable,str(P1/'scripts/cleanup_runtime.py'),'--launch-id',launch_id,
                        '--exclude',str(os.getpid())],capture_output=True,text=True,timeout=10)
                    save('fallback-cleanup.json',dict(exit=cleanup.returncode,output=cleanup.stdout))
        result=result or dict(state='experiment_error',stop_verified=False)
        result.update(scope='actual Gazebo/ROS odometry, existing legacy HTTP; no guarded ROS protection claim',
                      launch_exit=None if launch is None else launch.returncode,
                      io_workers_after_close=[c.snapshot() for c in clients],
                      collector_after_close=None if monitor is None else monitor.snapshot(),
                      runtime_dir=None if runtime is None else str(runtime),provider_run_dir=None if provider_run is None else str(provider_run))
        if runtime is not None and (runtime/'cleanup.json').exists():
            result['owned_cleanup']=json.loads((runtime/'cleanup.json').read_text())
        if provider_run is not None and (provider_run/'report.json').exists():
            save('p1-report.json',json.loads((provider_run/'report.json').read_text()))
            observations=[json.loads(line)['observation'] for line in (provider_run/'trajectory.jsonl').read_text().splitlines() if line]
            valid=[row for row in observations if row.get('validity')=='valid']
            if valid and plan and plan['status']=='found' and not getattr(hooks,'provider_only',False):
                measured=metrics(valid,plan['poses'],grid,vehicle)
                measured['metric_scope']='valid actual Gazebo odometry control observations vs full planned polyline; geometric replay only'
                measured['excluded_invalid_observations']=len(observations)-len(valid)
                save('metrics.json',measured)
        save('result.json',result)
        try:save('assessment.json',dict(passed=None,scope='provider lifecycle only; task results belong to P2') if getattr(hooks,'provider_only',False) else assess(output,case))
        except (OSError,ValueError,KeyError) as error:save('assessment.json',dict(passed=False,errors=['ASSESSMENT_ERROR: '+str(error)]))
    return result


def main():
    from .gazebo_scenarios import load_suite, run_suite
    parser=argparse.ArgumentParser(description='Owned Gazebo regression: fixed scenarios, isolated launches, quality gates')
    parser.add_argument('--suite',type=Path,default=P2/'examples/gazebo/suite.json')
    parser.add_argument('--scenario',default='all')
    parser.add_argument('--repeats',type=int,default=2)
    parser.add_argument('--domain',type=int,default=146)
    parser.add_argument('--gui',action='store_true')
    parser.add_argument('--rviz-config',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:
        cases=load_suite(args.suite)
        if args.scenario!='all':
            cases=[c for c in cases if c['id']==args.scenario]
            if not cases:raise ValueError('UNKNOWN_SCENARIO')
        if not 1<=args.repeats<=10 or not 0<=args.domain<=232:raise ValueError('INVALID_REPEATS_OR_DOMAIN')
        if os.name!='posix':raise ValueError('LINUX_WSL_REQUIRED')
        summary=run_suite(args.output,cases,args.repeats,
            lambda output,case:run_case(output,case,domain=args.domain,gui=args.gui,rviz_config=args.rviz_config))
    except (ValueError,OSError) as error:parser.error(str(error))
    print(json.dumps(summary,ensure_ascii=False,indent=2))
    return 0 if summary['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
