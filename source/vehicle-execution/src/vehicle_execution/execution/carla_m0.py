"""Isolated CARLA 0.9.15 M0 probe, not MPC, ROS or Autoware integration.

Default is read-only. Motion requires --drive, an asynchronous world without
vehicles, and actors created by this probe. Never loads/resets/ticks the world.
"""
import argparse
import importlib
import json
import math
from pathlib import Path
import sys
import time
import uuid


def run_probe(client, sdk, *, drive=False):
    result = dict(schema='p1-carla-m0-0.1', run_id=uuid.uuid4().hex,
                  status='blocked', reason=None, stop_verified=False,
                  evidence_layer='carla_api_probe', samples=[], cleanup_errors=[])
    vehicle = sensor = None
    try:
        result['client_version'] = client.get_client_version()
        result['server_version'] = client.get_server_version()
        if result['client_version'] != '0.9.15' or result['server_version'] != '0.9.15':
            result['reason'] = 'VERSION_MISMATCH'
            return result
        world = client.get_world()
        result['map'] = world.get_map().name
        result['synchronous_mode'] = world.get_settings().synchronous_mode
        if not drive:
            result.update(status='observed', reason='READ_ONLY_NO_MOTION')
            return result
        if result['synchronous_mode']:
            result['reason'] = 'SYNC_WORLD_REQUIRES_EXPLICIT_TICK_OWNER'
            return result
        if world.get_actors().filter('vehicle.*'):
            result['reason'] = 'WORLD_HAS_VEHICLES'
            return result
        spawns = world.get_map().get_spawn_points()
        if not spawns:
            result['reason'] = 'NO_SPAWN_POINTS'
            return result
        library = world.get_blueprint_library()
        # Matched first interface candidate; no claim of calibrated EV dynamics.
        vehicle = world.try_spawn_actor(library.find('vehicle.toyota.prius'), spawns[0])
        if vehicle is None:
            result['reason'] = 'SPAWN_BLOCKED'
            return result
        result['actor_id'] = vehicle.id
        sensor = world.spawn_actor(library.find('sensor.other.collision'), sdk.Transform(), attach_to=vehicle)
        collisions = []
        sensor.listen(lambda event: collisions.append(event.frame))
        initial = world.get_snapshot()
        start_sim = previous_sim = float(initial.timestamp.elapsed_seconds)
        start_frame = initial.frame
        previous_frame = start_frame
        origin = vehicle.get_transform().location
        start_wall = time.monotonic()
        stationary_since = None
        braking = False
        result.update(status='failed', reason='STOP_NOT_VERIFIED')
        # Offscreen asynchronous servers can advance hundreds of tiny frames
        # per simulated second. Wall/simulation deadlines define the budget.
        for _ in range(20000):
            wall_elapsed = time.monotonic() - start_wall
            if wall_elapsed > 15.:
                result['reason'] = 'WALL_DEADLINE'
                break
            snapshot = world.wait_for_tick(.5)
            sim = float(snapshot.timestamp.elapsed_seconds)
            if not math.isfinite(sim) or sim <= previous_sim or snapshot.frame <= previous_frame:
                result['reason'] = 'SIMULATION_NOT_ADVANCING'
                break
            previous_sim, previous_frame = sim, snapshot.frame
            velocity = vehicle.get_velocity()
            transform = vehicle.get_transform()
            values = [velocity.x, velocity.y, velocity.z, transform.location.x,
                      transform.location.y, transform.location.z, transform.rotation.yaw]
            if not all(math.isfinite(v) for v in values):
                result['reason'] = 'NONFINITE_OBSERVATION'
                break
            speed = math.hypot(velocity.x, velocity.y)
            elapsed = sim-start_sim
            travel = math.dist((origin.x, origin.y, origin.z), values[3:6])
            horizontal_travel = math.hypot(values[3]-origin.x, values[4]-origin.y)
            settling = elapsed < 1.
            braking = braking or elapsed >= 3. or speed >= 1. or travel >= 2.
            command = sdk.VehicleControl(throttle=0. if braking or settling else .3,
                                         brake=1. if braking or settling else 0., steer=0.)
            result['samples'].append(dict(frame=snapshot.frame, sim_time_s=sim,
                wall_elapsed_s=wall_elapsed, position_carla_m=values[3:6],
                yaw_carla_deg=values[6], speed_mps=speed,
                horizontal_displacement_m=horizontal_travel,
                throttle=command.throttle, brake=command.brake))
            if collisions or speed > 2. or travel > 3.:
                result['reason'] = 'COLLISION' if collisions else 'MOTION_ENVELOPE_EXCEEDED'
                break
            vehicle.apply_control(command)
            if braking and speed <= .05:
                stationary_since = sim if stationary_since is None else stationary_since
                if sim-stationary_since >= .5:
                    moved = any(row['speed_mps'] > .05 and row['horizontal_displacement_m'] >= .1
                                for row in result['samples'])
                    result.update(status='passed' if moved else 'failed',
                                  reason='MOTION_AND_STOP_VERIFIED' if moved else 'NO_MOTION',
                                  stop_verified=True)
                    break
            else:
                stationary_since = None
            if elapsed > 8.:
                result['reason'] = 'SIM_DEADLINE'
                break
        result['collision_frames'] = list(collisions)
    except Exception as exc:
        result.update(status='failed' if vehicle is not None else 'blocked',
                      reason=type(exc).__name__, error=str(exc))
    finally:
        # Cleanup is resource management, not measured proof of physical stop.
        if vehicle is not None:
            try:
                vehicle.apply_control(sdk.VehicleControl(throttle=0., brake=1., steer=0.))
            except Exception as exc:
                result['cleanup_errors'].append('brake: '+str(exc))
        for name, actor in (('sensor', sensor), ('vehicle', vehicle)):
            if actor is not None:
                try:
                    if name == 'sensor':
                        actor.stop()
                    if not actor.destroy():
                        raise RuntimeError('destroy returned false')
                except Exception as exc:
                    result['cleanup_errors'].append(name+': '+str(exc))
        if result['cleanup_errors']:
            result.update(status='failed', reason='CLEANUP_FAILED')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--drive', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    # Refuse overwriting previous evidence, including failed experiments.
    with args.output.open('x', encoding='utf-8') as handle:
        json.dump(dict(status='started', drive_requested=args.drive), handle)
    try:
        sdk = importlib.import_module('carla')
        client = sdk.Client(args.host, args.port)
        client.set_timeout(2.)
        result = run_probe(client, sdk, drive=args.drive)
    except Exception as exc:
        result = dict(status='blocked', reason=type(exc).__name__, error=str(exc),
                      stop_verified=False, evidence_layer='environment_preflight')
    result['python_version'] = sys.version
    result['endpoint'] = dict(host=args.host, port=args.port)
    result['drive_requested'] = args.drive
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({key: result[key] for key in ('status', 'reason', 'stop_verified')}))
    return 0 if result['status'] in ('observed', 'passed') else 2


if __name__ == '__main__':
    raise SystemExit(main())
