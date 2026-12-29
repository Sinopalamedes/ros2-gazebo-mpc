"""P2-owned course orchestration; P1 remains the only control/tick owner.

Explicit scene selection prepares an idle world. No reset during an active task.
"""
import argparse
import hashlib
import json
import math
import time
from pathlib import Path
import carla
from feedback_agent.planning.carla_courses import build_course,course_matches
from feedback_agent.planning.carla_corridor import corridor_plan
from vehicle_execution.execution.carla_tracking import run_tracking
from vehicle_execution.execution.carla_route import verify_map
from vehicle_execution.execution.carla_lease import control_lease
from vehicle_execution.observability.carla_camera import CameraClient
from vehicle_execution.observability.carla_telemetry import TelemetryWriter


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--scene',choices=('straight','curve','s_bend','diamond','static_box','static_wall'),required=True)
    parser.add_argument('--controller',choices=('baseline','stanley'),default='baseline')
    parser.add_argument('--global-planner',choices=('astar','dijkstra'),default='astar')
    parser.add_argument('--policy',choices=('detour','stop'),default='detour')
    parser.add_argument('--managed-server',action='store_true')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    writer=TelemetryWriter(args.output/'telemetry.ndjson');wrapper=None;props=[]
    result=dict(status='blocked',reason='NOT_STARTED',stop_verified=False,cleanup_errors=[])
    stage='not_started';stages=[]
    planning_sources={name:hashlib.sha256((Path(__file__).resolve().parents[1]/'planning'/name).read_bytes()).hexdigest()
                      for name in ('carla_courses.py','carla_corridor.py','road_network.py','geometry.py')}
    def mark(value):
        nonlocal stage
        stage=value;entry=dict(kind='preparation',stage=value,wall_time_s=time.time())
        stages.append(entry);writer(entry)
    lease=control_lease();lease_entered=False
    try:
        lease.__enter__();lease_entered=True
        mark('connect')
        client=carla.Client('127.0.0.1',2450);client.set_timeout(30.)
        mark('observe_idle_world')
        world=client.get_world()
        if world.get_settings().synchronous_mode or world.get_actors().filter('vehicle.*'):raise RuntimeError('WORLD_NOT_IDLE')
        current_generated='OpenDriveMap' in world.get_map().name
        requested_generated=args.scene not in ('straight','curve')
        if current_generated!=requested_generated and not args.managed_server:
            raise RuntimeError('EXTERNAL_MAP_FAMILY_SWITCH_REQUIRES_MANAGED_SERVER')
        if (args.output/'cancel.request').exists():raise RuntimeError('CANCELLED_BEFORE_PREPARATION')
        profile=json.loads(args.profile.read_text(encoding='utf-8'))
        profile.update(controller=args.controller,cruise_coast=True,goal_brake_radius_m=.03,progress_mode='route_arc')
        profile['control']['position_tolerance']=.05
        profile['controller_settings']['goal_margin_m']=.02
        planner=None
        if args.scene in ('straight','curve'):
            mark('load_town01')
            if not world.get_map().name.endswith('/Town01'):world=client.load_world('Town01')
        else:
            course=build_course(args.scene if args.scene in ('s_bend','diamond') else 'straight')
            (args.output/'course.xodr').write_text(course['opendrive'],encoding='utf-8')
            if world.get_actors().filter('static.prop.*'):raise RuntimeError('WORLD_HAS_UNOWNED_STATIC_PROPS')
            current_map=world.get_map()
            if course_matches(current_map.name,current_map.to_opendrive(),course['map_opendrive_sha256']):
                mark('reuse_course')
            else:
                mark('generate_course')
                world=client.generate_opendrive_world(course['opendrive'],carla.OpendriveGenerationParameters(
                    vertex_distance=.5,max_road_length=50.,wall_height=.5,additional_width=.6,smooth_junctions=True,enable_mesh_visibility=True))
            profile.update(map=world.get_map().name.split('/')[-1],spawn_road_s=2.,
                           route_length_m=math.floor(course['length_m']-7),wall_timeout_s=180.)
            profile['control']['timeout']=120.
            boxes=[]
            if args.scene in ('static_box','static_wall'):
                ys=[4.] if args.scene=='static_box' else [i*.6 for i in range(15)]
                for y in ys:
                    prop=world.try_spawn_actor(world.get_blueprint_library().find('static.prop.box01'),
                        carla.Transform(carla.Location(x=18.,y=y,z=.03)))
                    if prop is None:raise RuntimeError('OBSTACLE_SPAWN_FAILED')
                    props.append(prop);prop.set_simulate_physics(False)
                    box=prop.bounding_box;loc=prop.get_transform().transform(box.location)
                    boxes.append(dict(x=loc.x,y=-loc.y,size=2*max(box.extent.x,box.extent.y)))
            def planner(reference,state,identity):
                mark('plan_global_local')
                plan=corridor_plan(course['centerline'],boxes,map_identity=identity,reference=reference,start_yaw=state['yaw_rad'],algorithm=args.global_planner,policy=args.policy)
                (args.output/'planning.json').write_text(json.dumps(plan,indent=2),encoding='utf-8')
                writer(dict(kind='planning',planning=plan))
                return plan
        mark('verify_map')
        profile['map_opendrive_sha256']=verify_map(world.get_map().to_opendrive())
        (args.output/'effective-profile.json').write_text(json.dumps(profile,indent=2),encoding='utf-8')
        if (args.output/'cancel.request').exists():raise RuntimeError('CANCELLED_BEFORE_CONTROL')
        wrapper=CameraClient(client,carla,args.output,world=world)
        mark('control')
        result=run_tracking(wrapper,carla,profile,observer=writer,realtime=True,
            cancelled=lambda:(args.output/'cancel.request').exists(),reference_planner=planner)
    except Exception as exc:result.update(status='blocked',reason=str(exc),error_type=type(exc).__name__,error_stage=stage)
    finally:
        if wrapper is not None:
            try:wrapper.world.close()
            except Exception as exc:wrapper.world.errors.append(str(exc))
        for prop in props:
            try:
                if not prop.destroy():raise RuntimeError('OBSTACLE_DESTROY_FAILED')
            except Exception as exc:result['cleanup_errors'].append(str(exc))
        writer.close()
        if lease_entered:lease.__exit__(None,None,None)
    if result['cleanup_errors']:result.update(status='failed',reason='CLEANUP_FAILED')
    result['preparation_stages']=stages
    result['planning_source_sha256']=planning_sources
    result['telemetry_transport']=dict(dropped=writer.dropped,errors=writer.errors)
    if wrapper is not None:result['camera_capture']=dict(frames=wrapper.world.frames,errors=wrapper.world.errors)
    pending=args.output/'result.tmp';pending.write_text(json.dumps(result,indent=2),encoding='utf-8')
    pending.replace(args.output/'result.json')
    return 0 if result['status'] in ('passed','cancelled','blocked') else 2


if __name__=='__main__':raise SystemExit(main())
