"""Read the current owned simulated lidar before selecting a post-stop action."""
import json
import math
from pathlib import Path
import time


def read_lidar(directory,launch_id,sim_time,*,now=None):
    now=time.monotonic() if now is None else now
    try:
        path=Path(directory)/'lidar-observation.json'
        if path.stat().st_size>16384:
            raise ValueError('oversized observation')
        value=json.loads(path.read_text(encoding='utf-8'))
        age=now-value['received_monotonic_s']
        simulation_age=sim_time-value['sim_time_s']
        distance=value['front_min_m']
        if (value.get('schema_version')!='vehicle-lidar-0.1' or value.get('launch_id')!=launch_id or
                value.get('frame_id')!='limo_lidar' or not 1<=value.get('beams',0)<=4096 or
                not math.isfinite(age) or not 0<=age<=1.5 or not -.3<=simulation_age<=.6 or
                distance is not None and (not math.isfinite(distance) or distance<0)):
            raise ValueError('invalid or stale observation')
        return dict(value,status='valid',obstacle_detected=distance is not None and distance<=3.)
    except (OSError,ValueError,TypeError,KeyError):
        return dict(status='unavailable',obstacle_detected=None,source='Gazebo gpu_lidar /vehicle/scan')


def plan_after_obstacle(bundle,vehicle,start,goal,selection,scan):
    from ..planning.road_scene import plan_road
    if scan.get('status')!='valid':
        selected,reason,message='STOP_SENSOR_UNAVAILABLE','OBSTACLE_SENSOR_UNAVAILABLE','已停稳：激光观测缺失或过期，保持停车。'
    elif scan.get('obstacle_detected') is not True:
        selected,reason,message='STOP_OBSERVATION_CONFLICT','OBSTACLE_NOT_CONFIRMED','已停稳：地图风险与当前激光观测不一致，保持停车。'
    elif selection['decision']=='conservative_stop':
        selected,reason,message='STOP_OBSTACLE_POLICY','OBSTACLE_POLICY_STOP','激光确认前方障碍，按保守策略保持停车，目标未完成。'
    else:
        plan=plan_road(bundle,vehicle,start,goal,selection)
        if plan['status']=='found':
            plan['obstacle_decision']=dict(selected='DETOUR_VALIDATED',reason='OBSTACLE_DETOUR_VALIDATED',
                message='已停稳并由激光确认障碍，绕行参考通过足迹检查，继续执行。',observation=scan)
            return plan
        selected,reason,message='STOP_NO_VALID_DETOUR','OBSTACLE_NO_VALID_DETOUR','激光确认前方障碍，未找到道路内可行绕行，保持停车，目标未完成。'
    decision=dict(selected=selected,reason=reason,message=message,observation=scan)
    return dict(status='not_found',reason=reason,local_plan=dict(poses=[]),obstacle_decision=decision)
