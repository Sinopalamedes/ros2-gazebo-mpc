"""Draft validation only; never modifies a provider or grants motion authority."""
import math
from pathlib import Path
import json
from .gazebo_scenarios import static_grid
from .road_scenarios import ROAD_WORLDS,load_road_scene
from ..planning.geometry import Grid,Vehicle,ValidationBudget,collision,finite
from ..planning.navigation import options


def examples():
    maps=Path(__file__).resolve().parents[2]/'examples/maps'
    q=json.loads((maps/'karlsruhe-execution.json').read_text(encoding='utf-8'))
    road=dict(start=[0.,0.,q['start'][2]],goal=[q['goal'][k]-q['start'][k] for k in (0,1)])
    return dict(empty=dict(start=[0.,0.,0.],goal=[8.,3.]),
                **{'route-obstacle':dict(start=[0.,0.,0.],goal=[8.,3.]),**{key:road for key in ROAD_WORLDS}})


def preflight(args, *, current_world, observation, vehicle):
    controller=args.get('controller','baseline')
    if controller not in ('baseline','stanley'):raise ValueError('INVALID_CONTROLLER')
    world=args.get('world',current_world)
    if world not in examples():raise ValueError('INVALID_WORLD')
    selection=options(args.get('selection'))
    if world in ROAD_WORLDS and selection['global_planner']=='clearance_astar':
        raise ValueError('CLEARANCE_ASTAR_REQUIRES_GRID_SCENE')
    if world in ROAD_WORLDS and selection['local_planner']=='curvature_hybrid_astar':
        raise ValueError('CURVATURE_PLANNER_REQUIRES_GRID_SCENE')
    mode=args.get('start_mode','current');goal_mode=args.get('goal_mode','custom')
    if mode not in ('current','scene','custom') or goal_mode not in ('scene','custom'):raise ValueError('INVALID_ENDPOINT_MODE')
    default=examples()[world]
    start=(list(default['start']) if mode=='scene' or (mode=='current' and world!=current_world) or (mode=='current' and observation is None)
           else [observation['vehicle_state'][k] for k in ('x_m','y_m','yaw_rad')] if mode=='current'
           else args.get('start'))
    goal=list(default['goal']) if goal_mode=='scene' else args.get('goal')
    if (not isinstance(start,list) or len(start)!=3 or not isinstance(goal,list) or len(goal)!=2
            or any(not finite(v) or abs(v)>40 for v in start[:2]+goal)
            or not finite(start[2]) or abs(start[2])>math.pi):raise ValueError('INVALID_CONFIGURATION_ENDPOINTS')
    maps=Path(__file__).resolve().parents[2]/'examples/maps'
    model='limo' if vehicle.get('profile_id')=='limo-harmonic' else None
    grid=load_road_scene(maps,world,vehicle_profile=model)['local_grid'] if world in ROAD_WORLDS else static_grid(world)
    if collision(Grid.parse(grid),Vehicle.parse(vehicle),start,ValidationBudget()):raise ValueError('CONFIGURATION_START_COLLISION_OR_OUTSIDE')
    return dict(world=world,start=start,goal=goal,selection=selection,start_mode=mode,goal_mode=goal_mode,controller=controller)


def needs_reset(spec,current_world,observation,connected,force=False):
    if force:return 'USER_RESTART'
    if not connected:return 'P1_NOT_CONNECTED'
    if spec['world']!=current_world:return 'SCENE_CHANGED'
    if observation is None:raise ValueError('CURRENT_P1_STATE_UNKNOWN')
    v=observation['vehicle_state']
    if (math.dist(spec['start'][:2],[v['x_m'],v['y_m']])>.05
            or abs(math.remainder(spec['start'][2]-v['yaw_rad'],2*math.pi))>.05):return 'START_CHANGED'
    return None
