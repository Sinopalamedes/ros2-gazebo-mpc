"""Read-only plotting projection. Restoring a plot never restores motion authority."""
from copy import deepcopy
import json


def navigation_plot(navigation, road_lanes=()):
    if not navigation:return None
    return deepcopy(dict(plan_id=navigation.get('plan_id'),frame_id='world' if navigation.get('scope')=='runtime' else 'map_local',
        identity=navigation.get('identity'),map_sha256=navigation.get('map_sha256'),
        global_path=(navigation.get('global_plan') or {}).get('poses',[]),
        guide_path=(navigation.get('global_plan') or {}).get('poses',[]),
        planned_path=(navigation.get('local_plan') or {}).get('poses',[]),
        preview_path=(navigation.get('local_plan') or {}).get('poses',[]),
        start_pose=navigation.get('start_pose'),goal_xy_m=navigation.get('goal_xy_m'),
        waypoints=navigation.get('waypoints',[]),road_lanes=road_lanes,
        avoidance=navigation.get('avoidance'),
        known_obstacles=navigation.get('known_obstacles',[])))


def restore_plot(store, view):
    """Load legacy context once on selection/startup, never in the polling path."""
    if not view or view.get('navigation_plot'):return view
    view=deepcopy(view);directory=store.directory(view['task_id'])
    try:
        context=json.loads((directory/'context.json').read_text(encoding='utf-8'))
        view['navigation_plot']=navigation_plot(context.get('navigation'))
        if not view.get('active_segment'):
            plans=[json.loads(row) for row in (directory/'segment-plans.jsonl').read_text(encoding='utf-8').splitlines()]
            if plans:
                bindings={}
                trace=directory/'trace.jsonl'
                if trace.exists():
                    for row in trace.read_text(encoding='utf-8').splitlines():
                        event=json.loads(row)
                        if event.get('event')=='action_bound':bindings[event.get('point_id')]=event.get('action_id')
                p=plans[-1];action=bindings.get(p['point_id'])
                view['active_segment']=dict(point_id=p['point_id'],index=len(plans),count=len(view.get('points',[])),
                    reference=p.get('poses',[]),status='historical_reference' if action else 'historical_unverified',
                    action_id=action,request_id=view.get('request_id') if action==view.get('action_id') else None)
    except (OSError,ValueError,KeyError):pass  # Older records may have no navigation context.
    return view


def project(task, preview, observation, fresh, identity, *, running=False, history=False):
    saved=(task or {}).get('navigation_plot')
    is_preview=bool(preview and (not saved or preview.get('plan_id')!=saved.get('plan_id')) and not history)
    n=navigation_plot(preview) if is_preview else saved
    mode='preview' if is_preview else 'execution' if running and not history else 'history'
    if not n and not task:return dict(mode='empty',global_path=[],local_path=[],actual_path=[],reference_path=[],vehicle=None)
    n=n or {};active=None if is_preview else (task or {}).get('active_segment')
    bound=bool(active and active.get('status') in ('executing','verified','historical_reference'))
    matching=bool(identity and n.get('identity') and identity==n['identity'])
    if not is_preview and not n.get('identity') and task:matching=bool(identity and task.get('identity')==identity)
    observation_matches=bool(observation and identity and observation.get('frame_id')=='world' and
        (observation.get('run_id'),observation.get('episode_id'))==(identity.get('run_id'),identity.get('episode_id')))
    live=bool(mode in ('execution','preview') and n.get('frame_id','world')=='world' and fresh and matching and observation_matches)
    last=observation if mode=='execution' and matching and observation_matches else (task or {}).get('last_plot_observation') if mode=='execution' else None
    if mode=='preview':last=observation if live else None
    if mode=='history':last=(task or {}).get('final_observation') or (task or {}).get('last_plot_observation')
    result=dict(mode=mode,plan_id=n.get('plan_id'),task_id=None if is_preview else (task or {}).get('task_id'),
        frame_id=n.get('frame_id','world'),global_path=n.get('global_path',[]),
        guide_path=n.get('guide_path',n.get('global_path',[])),
        planned_path=(active or {}).get('planned_path',(active or {}).get('reference',n.get('planned_path',n.get('preview_path',[])))),
        local_path=n.get('preview_path',[]) if is_preview else (active.get('reference',[]) if bound else []),
        reference_path=[] if is_preview else (task or {}).get('reference',[]),
        actual_path=[] if is_preview else (task or {}).get('trajectory',[]),
        road_lanes=n.get('road_lanes',[]),known_obstacles=n.get('known_obstacles',(task or {}).get('known_obstacles',[])),
        start_pose=n.get('start_pose'),goal_xy_m=n.get('goal_xy_m'),waypoints=n.get('waypoints',[]),
        active_segment=active,vehicle=None if not last else last.get('vehicle_state'),
        tracking_quality=None if is_preview else (task or {}).get('tracking_quality'),
        avoidance=n.get('avoidance') if is_preview else (active or {}).get('avoidance'),
        observation_id=None if not last else last.get('observation_id'),
        sim_time_s=None if not last else last.get('sim_time_s'),vehicle_live=live,
        vehicle_kind='live' if live else 'historical' if mode=='history' else 'stale' if last else 'unknown')
    return deepcopy(result)
