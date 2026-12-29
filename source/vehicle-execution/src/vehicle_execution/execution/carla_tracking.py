"""Single-vehicle CARLA experiment using the existing P1 execution controller."""
import argparse
from copy import deepcopy
from dataclasses import asdict
import hashlib
import importlib
import json
import math
import platform
from pathlib import Path
import time

from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.execution import Execution
from vehicle_execution.execution.carla_route import capture_route, replay_route, verify_map
from vehicle_execution.execution.carla_coast import should_coast
from vehicle_execution.execution.carla_planning_contract import planned_path
from vehicle_execution.execution.carla_lease import control_lease,ControlSourceBusy


def validate_profile(profile):
    if profile.get('progress_mode','radial') not in ('radial','route_arc'):raise ValueError('INVALID_PROGRESS_MODE')
    for key in ('spawn_lateral_m','spawn_yaw_offset_rad'):
        value=profile.get(key,0.)
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or abs(value)>.03:
            raise ValueError('INVALID_SPAWN_PERTURBATION')
    if type(profile.get('cruise_coast',False)) is not bool:
        raise ValueError('INVALID_CRUISE_COAST')
    if 'map_opendrive_sha256' in profile:
        digest = profile['map_opendrive_sha256']
        if not isinstance(digest, str) or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
            raise ValueError('INVALID_MAP_DIGEST')
    cfg = Config(**profile['control'])
    radius=profile.get('goal_brake_radius_m',cfg.position_tolerance)
    if isinstance(radius,bool) or not isinstance(radius,(int,float)) or not math.isfinite(radius) or not 0<radius<=cfg.position_tolerance:
        raise ValueError('INVALID_GOAL_BRAKE_RADIUS')
    if cfg.dt != .1 or cfg.max_speed > 2. or cfg.timeout > 120.:
        raise ValueError('UNSUPPORTED_CONTROL_ENVELOPE')
    if type(profile['spawn_index']) is not int or profile['spawn_index'] < 0:
        raise ValueError('INVALID_SPAWN_INDEX')
    if profile.get('spawn_alignment', 'original') not in ('original', 'lane_center'):
        raise ValueError('INVALID_SPAWN_ALIGNMENT')
    if 'spawn_road_s' in profile:
        value=profile['spawn_road_s']
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not .5<=value<=5:
            raise ValueError('INVALID_ROAD_SPAWN')
    for name, lower, upper in (('route_length_m', 2., 90.), ('throttle_gain', 0., 1.),
                               ('brake_gain', 0., 1.), ('wall_timeout_s', 0., 300.)):
        value = profile[name]
        if isinstance(value, bool) or not math.isfinite(value) or not lower < value <= upper:
            raise ValueError('INVALID_PROFILE_'+name)
    offset = profile['rear_axle_offset_m']
    if not math.isfinite(offset) or not -cfg.wheelbase <= offset <= 0:
        raise ValueError('INVALID_REAR_AXLE_OFFSET')
    if profile.get('controller','baseline') not in ('baseline','stanley'):
        raise ValueError('UNKNOWN_CARLA_CONTROLLER')
    create_controller(profile.get('controller','baseline'), profile['controller_settings'])
    if 'captured_route' in profile:
        route = profile['captured_route']
        if route != capture_route(route['map'], route['points'], route['start_yaw_rad']) or route['map'] != profile['map']:
            raise ValueError('ROUTE_IDENTITY_MISMATCH')
    return cfg


def measured_state(transform, velocity, rear_axle_offset_m):
    yaw = math.radians(transform.rotation.yaw)
    return State(transform.location.x + rear_axle_offset_m*math.cos(yaw),
                 -transform.location.y - rear_axle_offset_m*math.sin(yaw),
                 -yaw, math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2))


def actuator_command(acceleration, steering, max_steer, throttle_gain, brake_gain):
    values = (acceleration, steering, max_steer, throttle_gain, brake_gain)
    if not all(math.isfinite(v) for v in values) or min(values[2:]) <= 0:
        raise ValueError('INVALID_ACTUATOR_MAPPING')
    return dict(throttle=min(1., max(0., acceleration*throttle_gain)),
                brake=min(1., max(0., -acceleration*brake_gain)),
                steer=max(-1., min(1., -steering/max_steer)))


def request_cancel(engine, action_id, cancelled, requested):
    if not requested and cancelled is not None and cancelled():
        engine.cancel_action('console-cancel',engine.episode_id,action_id)
        return True
    return requested


def emergency_stop(world,vehicle,sdk):
    report=dict(verified=False,samples=[])
    started=time.monotonic();low=0;previous_frame=None
    vehicle.apply_control(sdk.VehicleControl(throttle=0.,brake=1.,steer=0.))
    for _ in range(20):
        if time.monotonic()-started>3.:break
        frame=world.tick();velocity=vehicle.get_velocity()
        if previous_frame is not None and frame<=previous_frame:
            report['reason']='FRAME_NOT_ADVANCING';break
        previous_frame=frame
        speed=math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)
        if not math.isfinite(speed):break
        report['samples'].append(dict(frame=frame,speed_mps=speed))
        low=low+1 if speed<=.05 else 0
        if low>=6:report['verified']=True;break
    return report


def collision_evidence(event):
    impulse=event.normal_impulse
    values=[impulse.x,impulse.y,impulse.z]
    return dict(frame=event.frame,other_actor_id=event.other_actor.id,
                other_actor_type=event.other_actor.type_id,
                normal_impulse=values if all(math.isfinite(v) for v in values) else None)


def run_tracking(client,sdk,profile,**options):
    try:
        with control_lease():return _run_tracking(client,sdk,profile,**options)
    except ControlSourceBusy:
        return dict(status='blocked',reason='CONTROL_SOURCE_BUSY',samples=[],cleanup_errors=[],
                    profile=profile,stop_verified=False,evidence_layer='carla_control_ownership')


def _run_tracking(client, sdk, profile, *, observer=None, realtime=False, cancelled=None,reference_planner=None,prepared_world=None):
    result = dict(status='blocked', reason='NOT_STARTED', samples=[], cleanup_errors=[],
                  evidence_layer='carla_p1_control', profile=profile, stop_verified=False,
                  collision_frames=[],collision_events=[])
    result['observation_errors']=[]

    def notify(event):
        if observer is None or result['observation_errors']:
            return
        try:
            observer(event)
        except Exception as exc:
            result['observation_errors'].append(str(exc))
    project = Path(__file__).resolve().parents[3]
    files = ('execution/carla_tracking.py', 'execution/carla_route.py', 'execution/carla_coast.py', 'execution/carla_planning_contract.py','execution/carla_lease.py','execution/engine.py', 'control/mpc.py', 'control/stanley.py',
             'control/model.py', 'control/metrics.py', 'control/__init__.py')
    result['source_sha256'] = {name:hashlib.sha256(
        (project/'src/vehicle_execution'/name).read_bytes()).hexdigest() for name in files}
    result['profile_sha256'] = hashlib.sha256(json.dumps(profile, sort_keys=True).encode()).hexdigest()
    result['python_version'] = platform.python_version()
    result['host_platform'] = platform.platform()
    vehicle = sensor = world = original_settings = None
    try:
        cfg = validate_profile(profile)
        result['client_version'] = client.get_client_version()
        result['server_version'] = client.get_server_version()
        if result['client_version'] != '0.9.15' or result['server_version'] != '0.9.15':
            raise ValueError('VERSION_MISMATCH')
        world = client.get_world() if prepared_world is None else prepared_world
        result['map'] = world.get_map().name
        if result['map'].split('/')[-1] != profile['map']:
            raise ValueError('MAP_MISMATCH')
        if 'map_opendrive_sha256' in profile:
            result['map_opendrive_sha256'] = verify_map(world.get_map().to_opendrive(),
                                                       profile['map_opendrive_sha256'])
        if world.get_settings().synchronous_mode or world.get_actors().filter('vehicle.*'):
            raise ValueError('WORLD_NOT_IDLE_ASYNC')
        original_settings = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = profile['control']['dt']
        settings.substepping = True
        settings.max_substep_delta_time = .01
        settings.max_substeps = 10
        world.apply_settings(settings)
        if 'spawn_road_s' in profile:
            waypoint=world.get_map().get_waypoint_xodr(1,-1,profile['spawn_road_s'])
            if waypoint is None:raise ValueError('MISSING_ROAD_SPAWN')
            spawn=waypoint.transform
        else:
            spawn = world.get_map().get_spawn_points()[profile['spawn_index']]
        if profile.get('spawn_alignment') == 'lane_center':
            lane_transform = world.get_map().get_waypoint(spawn.location).transform
            spawn.location = sdk.Location(lane_transform.location.x, lane_transform.location.y,
                                          lane_transform.location.z+.3)
            spawn.rotation = lane_transform.rotation
        lateral=profile.get('spawn_lateral_m',0.)
        heading=math.radians(spawn.rotation.yaw)
        spawn.location.x-=lateral*math.sin(heading)
        spawn.location.y+=lateral*math.cos(heading)
        spawn.rotation.yaw+=math.degrees(profile.get('spawn_yaw_offset_rad',0.))
        vehicle = world.try_spawn_actor(world.get_blueprint_library().find(profile['vehicle']), spawn)
        if vehicle is None:
            raise RuntimeError('SPAWN_BLOCKED')
        vehicle.apply_control(sdk.VehicleControl(brake=1.))
        collisions = result['collision_frames']
        sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                   sdk.Transform(), attach_to=vehicle)
        def collision_callback(event):
            collisions.append(event.frame)
            try:result['collision_events'].append(collision_evidence(event))
            except Exception as exc:result['observation_errors'].append('collision evidence: '+str(exc))
        sensor.listen(collision_callback)
        for _ in range(10):
            world.tick()
        physics = vehicle.get_physics_control()
        result['vehicle_physics'] = dict(mass_kg=physics.mass,
            wheels=[dict(x=w.position.x, y=w.position.y, z=w.position.z,
                         max_steer_angle_deg=w.max_steer_angle) for w in physics.wheels])
        front_steer = [w.max_steer_angle for w in physics.wheels if w.max_steer_angle > 0]
        if not front_steer:
            raise ValueError('MISSING_STEERING_GEOMETRY')
        physical_max_steer = math.radians(min(front_steer))
        result['steering_mapping'] = dict(physical_max_steer_rad=physical_max_steer,
            source='CARLA wheel max_steer_angle; speed-dependent steering curve pending validation')
        transform = vehicle.get_transform()
        yaw = math.radians(transform.rotation.yaw)
        axles = {}
        for name, wheels in (('front', [w for w in physics.wheels if w.max_steer_angle > 0]),
                             ('rear', [w for w in physics.wheels if w.max_steer_angle == 0])):
            if len(wheels) != 2:
                raise ValueError('UNSUPPORTED_AXLE_LAYOUT')
            axles[name] = sum((w.position.x/100-transform.location.x)*math.cos(yaw)
                +(w.position.y/100-transform.location.y)*math.sin(yaw) for w in wheels)/2
        result['measured_geometry'] = dict(wheelbase_m=axles['front']-axles['rear'],
                                           rear_axle_offset_m=axles['rear'])
        if (abs(result['measured_geometry']['wheelbase_m']-cfg.wheelbase) > .02
                or abs(axles['rear']-profile['rear_axle_offset_m']) > .02
                or cfg.max_steer > physical_max_steer):
            raise ValueError('VEHICLE_PROFILE_MISMATCH')
        offset = profile['rear_axle_offset_m']
        state = measured_state(vehicle.get_transform(), vehicle.get_velocity(), offset)
        if 'captured_route' in profile:
            path = replay_route(profile['captured_route'], profile['map'], state)
        else:
            path = [[state.x_m, state.y_m]]
            waypoint = world.get_map().get_waypoint(vehicle.get_location())
            for _ in range(round(profile['route_length_m']/.5)):
                options = waypoint.next(.5)
                if len(options) != 1:
                    raise ValueError('AMBIGUOUS_OR_MISSING_ROUTE')
                waypoint = options[0]
                path.append([waypoint.transform.location.x, -waypoint.transform.location.y])
        if reference_planner is not None:
            planned=reference_planner(path,asdict(state),result.get('map_opendrive_sha256'))
            result['planning']=planned
            if planned.get('map_identity')!=result.get('map_opendrive_sha256'):
                raise ValueError('P2_MAP_IDENTITY_MISMATCH')
            if not planned.get('execution_ready'):
                result.update(status='blocked',reason=planned.get('decision','P2_NO_PATH'))
                return result
            path=planned_path(planned,path,asdict(state),result.get('map_opendrive_sha256'))
        if 'captured_route' in profile:result['input_route']=deepcopy(profile['captured_route'])
        result['captured_route'] = deepcopy(profile['captured_route']) if 'captured_route' in profile and reference_planner is None else capture_route(profile['map'], path, state.yaw_rad)
        result['measured_start_state'] = asdict(state)
        engine = Execution(config=cfg,goal_brake_radius_m=profile.get('goal_brake_radius_m'),progress_mode=profile.get('progress_mode','radial'))
        engine.state = state
        engine.controller = create_controller(profile.get('controller','baseline'), profile['controller_settings'])
        action = engine.follow_path('carla-control-baseline', engine.episode_id,
                                    'carla-reference', path)
        result.update(run_id=engine.run_id, episode_id=engine.episode_id,
                      action_id=action['action_id'], reference_world_rear_axle_m=path,
                      reference_sha256=hashlib.sha256(json.dumps(path).encode()).hexdigest(),
                      effective_control=asdict(cfg), status='failed')
        identity=dict(run_id=engine.run_id,episode_id=engine.episode_id,action_id=action['action_id'])
        box=vehicle.bounding_box
        notify(dict(kind='reference',frame_id='world',points=path,**identity,
                    body=dict(length_m=2*box.extent.x,width_m=2*box.extent.y,
                              center_offset_m=box.location.x-offset)))
        start = world.get_snapshot().timestamp.elapsed_seconds
        wall_start = time.perf_counter()
        previous_frame = -1
        previous_speed=state.speed_mps
        cancellation_requested=False
        for _ in range(math.ceil(cfg.timeout/cfg.dt)+30):
            if time.perf_counter()-wall_start > profile['wall_timeout_s']:
                raise TimeoutError('EXPERIMENT_WALL_TIMEOUT')
            tick_started = time.perf_counter()
            frame = world.tick()
            snapshot = world.get_snapshot()
            if frame != snapshot.frame or frame <= previous_frame:
                raise RuntimeError('FRAME_NOT_ADVANCING')
            previous_frame = frame
            state = measured_state(vehicle.get_transform(), vehicle.get_velocity(), offset)
            if state.speed_mps > cfg.max_speed+.5 or collisions:
                raise RuntimeError('COLLISION' if collisions else 'SPEED_ENVELOPE')
            solve_started = time.perf_counter()
            cancellation_requested=request_cancel(engine,action['action_id'],cancelled,cancellation_requested)
            row = engine.step(state, snapshot.timestamp.elapsed_seconds-start)
            solve_s = time.perf_counter()-solve_started
            if solve_s > .08:
                raise TimeoutError('CONTROL_BUDGET_EXCEEDED')
            command = actuator_command(row['control']['acceleration_mps2'], row['control']['steer_rad'],
                physical_max_steer, profile['throttle_gain'], profile['brake_gain'])
            target_speed=row['diagnostic'].get('target_speed_mps')
            if row['diagnostic'].get('solver_status')=='stopping':target_speed=0.
            active_action=engine.actions[action['action_id']]
            coasting=profile.get('cruise_coast',False) and should_coast(
                acceleration=row['control']['acceleration_mps2'],speed=state.speed_mps,
                target=target_speed,limit=cfg.max_speed,
                remaining=row['diagnostic'].get('braking_remaining_m'),max_accel=cfg.max_accel,
                running=active_action['state']=='running',pending=bool(active_action['pending']),
                override=bool(row['diagnostic'].get('supervisory_brake_override')),
                solver=row['diagnostic'].get('solver_status'))
            if coasting:command.update(throttle=0.,brake=0.)
            vehicle.apply_control(sdk.VehicleControl(**command))
            measured_steer=None
            try:
                measured_steer=-math.radians(sum(vehicle.get_wheel_steer_angle(wheel)
                    for wheel in (sdk.VehicleWheelLocation.FL_Wheel,sdk.VehicleWheelLocation.FR_Wheel))/2)
            except (AttributeError,RuntimeError):
                pass
            diagnostics=dict(cross_track_error_m=row['diagnostic'].get('cross_track_error_m'),
                cruise_coast_active=bool(coasting),
                heading_error_rad=row['diagnostic'].get('heading_error_rad'),
                speed_mps=state.speed_mps,target_speed_mps=target_speed,
                speed_error_mps=state.speed_mps-target_speed if target_speed is not None else None,
                acceleration_command_mps2=row['control']['acceleration_mps2'],
                acceleration_measured_mps2=(state.speed_mps-previous_speed)/cfg.dt,
                steer_command_rad=row['control']['steer_rad'],measured_front_wheel_mean_rad=measured_steer,
                throttle=command['throttle'],brake=command['brake'],solve_ms=solve_s*1000,
                remaining_distance_m=math.hypot(state.x_m-path[-1][0],state.y_m-path[-1][1]),
                sim_time_s=engine.sim_time,frame=frame)
            previous_speed=state.speed_mps
            sample=dict(frame=frame, sim_time_s=engine.sim_time,
                wall_elapsed_s=time.perf_counter()-wall_start, state=asdict(state),
                control=row['control'], actuator=command, solve_s=solve_s,
                tick_wall_s=solve_started-tick_started,
                cross_track_error_m=row['diagnostic'].get('cross_track_error_m'),diagnostics=diagnostics)
            result['samples'].append(sample)
            notify(dict(kind='sample',**identity,**sample))
            current = engine.get_action(engine.episode_id, action['action_id'])
            if current['state'] in ('succeeded', 'failed', 'cancelled', 'timed_out', 'interrupted'):
                result.update(status='passed' if current['state']=='succeeded' else 'cancelled' if current['state']=='cancelled' else 'failed',
                              reason=current['reason_code'], action=current,
                              stop_verified=state.speed_mps <= cfg.stop_speed)
                break
            if realtime:
                time.sleep(max(0.,engine.sim_time-(time.perf_counter()-wall_start)))
        errors = [row['cross_track_error_m'] for row in result['samples'] if row['cross_track_error_m'] is not None]
        result['metrics'] = dict(samples=len(errors),
            cross_track_rms_m=math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
            cross_track_max_m=max(errors) if errors else None,
            final_position_error_m=math.hypot(state.x_m-path[-1][0],state.y_m-path[-1][1]),
            solve_max_s=max((row['solve_s'] for row in result['samples']),default=None))
        result['collision_frames'] = collisions
        metrics = result['metrics']
        result['quality_passed'] = bool(errors and metrics['cross_track_rms_m'] <= .05
            and metrics['cross_track_max_m'] <= .1 and metrics['final_position_error_m'] <= .1)
        if result['status']=='passed' and not result['quality_passed']:
            result.update(status='failed', reason='QUALITY_GATE_FAILED')
    except Exception as exc:
        result.update(status='failed' if vehicle is not None else 'blocked',
                      reason=str(exc), error_type=type(exc).__name__)
    finally:
        if vehicle is not None and original_settings is not None and not result['stop_verified']:
            try:
                result['emergency_stop']=emergency_stop(world,vehicle,sdk)
                result['stop_verified']=result['emergency_stop']['verified']
            except Exception as exc:
                result['observation_errors'].append('emergency stop: '+str(exc))
        if vehicle is not None:
            try:
                vehicle.apply_control(sdk.VehicleControl(brake=1.))
                final_state=measured_state(vehicle.get_transform(),vehicle.get_velocity(),profile['rear_axle_offset_m'])
                if all(math.isfinite(v) for v in asdict(final_state).values()):
                    result['final_state']=asdict(final_state)
                    result['final_state_frame']=world.get_snapshot().frame
            except Exception as exc:
                result['cleanup_errors'].append(str(exc))
        for actor in (sensor, vehicle):
            if actor is not None:
                try:
                    if actor is sensor:
                        actor.stop()
                    if not actor.destroy():
                        raise RuntimeError('ACTOR_DESTROY_FAILED')
                except Exception as exc:
                    result['cleanup_errors'].append(str(exc))
        if original_settings is not None:
            try:
                world.apply_settings(original_settings)
            except Exception as exc:
                result['cleanup_errors'].append(str(exc))
        if result['cleanup_errors']:
            result.update(status='failed', reason='CLEANUP_FAILED')
    if 'run_id' in result:
        notify(dict(kind='result',run_id=result['run_id'],episode_id=result['episode_id'],
                    action_id=result['action_id'],status=result['status'],reason=result['reason'],
                    stop_verified=result['stop_verified'],metrics=result.get('metrics')))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', type=int, default=2450)
    parser.add_argument('--telemetry',type=Path,help='Exclusive new NDJSON observation stream')
    parser.add_argument('--realtime',action='store_true',help='Pace this experiment to simulation time')
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text(encoding='utf-8'))
    with args.output.open('x', encoding='utf-8') as handle:
        json.dump(dict(status='started', profile=profile), handle)
    writer=None
    try:
        if args.telemetry:
            from vehicle_execution.observability.carla_telemetry import TelemetryWriter
            writer=TelemetryWriter(args.telemetry)
        sdk = importlib.import_module('carla')
        client = sdk.Client('127.0.0.1', args.port)
        client.set_timeout(3.)
        result = run_tracking(client, sdk, profile,observer=writer,realtime=args.realtime)
    except Exception as exc:
        result = dict(status='blocked', reason=str(exc), error_type=type(exc).__name__)
    finally:
        if writer is not None:writer.close()
    if writer is not None:
        result['telemetry_transport']=dict(dropped=writer.dropped,errors=writer.errors)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({key:result.get(key) for key in ('status','reason','metrics','cleanup_errors')}))
    return 0 if result['status']=='passed' else 2


if __name__ == '__main__':
    raise SystemExit(main())
