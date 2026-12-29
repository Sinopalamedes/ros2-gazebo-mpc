"""Owned P1 CARLA task used by the P2 console. No Gazebo fallback."""
import argparse
import json
from pathlib import Path
import carla
from vehicle_execution.execution.carla_tracking import run_tracking
from vehicle_execution.observability.carla_camera import CameraClient
from vehicle_execution.observability.carla_telemetry import TelemetryWriter


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--port',type=int,default=2450)
    parser.add_argument('--prepare-owned-world',action='store_true')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    writer=TelemetryWriter(args.output/'telemetry.ndjson');wrapper=None
    result=dict(status='blocked',reason='NOT_STARTED',stop_verified=False)
    try:
        client=carla.Client('127.0.0.1',args.port);client.set_timeout(20.)
        world=client.get_world()
        if args.prepare_owned_world:
            world=client.get_world()
            if world.get_settings().synchronous_mode or world.get_actors().filter('vehicle.*'):
                raise RuntimeError('OWNED_WORLD_NOT_IDLE')
            if not world.get_map().name.endswith('/Town01'):
                world=client.load_world('/Game/Carla/Maps/Town01')
        wrapper=CameraClient(client,carla,args.output,world=world)
        result=run_tracking(wrapper,carla,json.loads(args.profile.read_text()),observer=writer,
                            realtime=True,cancelled=lambda:(args.output/'cancel.request').exists())
    except Exception as exc:result.update(status='blocked',reason=str(exc),error_type=type(exc).__name__)
    finally:
        if wrapper is not None:
            try:wrapper.world.close()
            except Exception as exc:wrapper.world.errors.append(str(exc))
        writer.close()
    result['telemetry_transport']=dict(dropped=writer.dropped,errors=writer.errors)
    if wrapper is not None:
        result['camera_capture']=dict(frames=wrapper.world.frames,errors=wrapper.world.errors)
    pending=args.output/'result.tmp';pending.write_text(json.dumps(result,indent=2),encoding='utf-8')
    pending.replace(args.output/'result.json')
    print(json.dumps({key:result.get(key) for key in ('status','reason','stop_verified','metrics')}),flush=True)
    return 0 if result['status'] in ('passed','cancelled') else 2


if __name__=='__main__':raise SystemExit(main())
