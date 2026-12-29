"""Seeded static geometry -> shared map/Gazebo truth -> P2 planning -> P1.

Owned instances only. Not sensor mapping, a city digital twin or model training.
All cases and scene bundles are frozen before the first launch.
"""
import argparse
import json
import math
import os
from pathlib import Path

from .gazebo import run_case
from .gazebo_scenarios import run_suite
from ..planning.geometry import digest,Grid,finite
from ..planning.lab import make_case,FAMILIES
from ..planning.navigation import options,ALGORITHMS
from ..planning.road_scene import scene


def physical_case(family,seed,selection=None,*,speed_mps=.5):
    if not finite(speed_mps) or not 0<speed_mps<=1.:raise ValueError('INVALID_PHYSICAL_SPEED')
    source=make_case(family,seed)
    start,goal=source['start_pose'],source['goal_xy_m']
    # A synthetic drivable area, NOT real lane or traffic semantics. The source
    # rectangle and boxes feed both rasterization and the reviewed P1 generator.
    network=dict(frame_id='map_local',nodes={'s':start[:2],'g':goal},
        edges=[dict(id='lab-area',u='s',v='g',cost_m=math.dist(start[:2],goal),geometry=[start[:2],goal])],
        lanes=[dict(id='lab-area',left=[[-3.,7.],[13.,7.]],right=[[-3.,-5.],[13.,-5.]])])
    obstacles=[dict(center_xy_m=[x,y],size_xyz_m=[w,h,1.]) for x,y,w,h in source['obstacles_xywh_m']]
    bundle=scene(network,start,goal,obstacles=obstacles)
    bundle.pop('scene_sha256')
    bundle['experiment']=dict(family=family,seed=seed,source_input=source,source_input_sha256=digest(source),
                              scope='synthetic static test area; not real urban road or sensor truth')
    bundle['scene_sha256']=digest(bundle)
    return dict(id=f'lab-{family}-{seed}',world='lab-'+family,goal_xy_m=bundle['goal_xy_m'],
                step_size_s=.001,desired_speed_mps=speed_mps,
                expected='not_started' if family=='blocked' else 'completed',
                navigation_selection=options(selection),
                limits=dict(tracking_rms_m=.05,tracking_max_m=.1,goal_distance_m=.1,repeat_goal_spread_m=.05),
                road_scene_bundle=bundle)


def load_snapshot(path):
    path=Path(path)
    if path.stat().st_size>32_000_000:raise ValueError('PHYSICAL_SNAPSHOT_SIZE_LIMIT')
    document=json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(document,dict):raise ValueError('INVALID_PHYSICAL_SNAPSHOT')
    cases=document.get('cases')
    if not isinstance(cases,list) or not 1<=len(cases)<=20:raise ValueError('INVALID_PHYSICAL_SNAPSHOT')
    names=set()
    for case in cases:
        try:
            if set(case)!={'id','world','goal_xy_m','step_size_s','desired_speed_mps','expected',
                           'navigation_selection','limits','road_scene_bundle'}:raise ValueError()
            bundle=case['road_scene_bundle'];experiment=bundle['experiment'];family=experiment['family'];seed=experiment['seed']
            checked=dict(bundle);signature=checked.pop('scene_sha256')
            if (family not in FAMILIES or type(seed) is not int or not 0<=seed<2**32 or
                    case['id']!=f'lab-{family}-{seed}' or case['id'] in names or case['world']!='lab-'+family or
                    signature!=digest(checked) or experiment['source_input_sha256']!=digest(experiment['source_input']) or
                    case['goal_xy_m']!=bundle['goal_xy_m'] or len(case['goal_xy_m'])!=2 or
                    any(not finite(v) or abs(v)>10 for v in case['goal_xy_m']) or
                    case['step_size_s']!=.001 or not finite(case['desired_speed_mps']) or not 0<case['desired_speed_mps']<=1. or
                    case['expected']!=('not_started' if family=='blocked' else 'completed') or
                    case['limits']!=dict(tracking_rms_m=.05,tracking_max_m=.1,goal_distance_m=.1,repeat_goal_spread_m=.05)):
                raise ValueError()
            if options(case['navigation_selection'])!=case['navigation_selection']:raise ValueError()
            Grid.parse(bundle['local_grid']);names.add(case['id'])
        except (KeyError,TypeError,ValueError):raise ValueError('INVALID_PHYSICAL_SNAPSHOT_CASE') from None
    return cases


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--families',nargs='+',choices=FAMILIES)
    parser.add_argument('--seeds',nargs='+',type=int)
    parser.add_argument('--replay',type=Path)
    parser.add_argument('--global-planner',choices=ALGORITHMS['global_planners'])
    parser.add_argument('--local-planner',choices=ALGORITHMS['local_planners'])
    parser.add_argument('--decision',choices=ALGORITHMS['decisions'])
    parser.add_argument('--speed-mps',type=float)
    parser.add_argument('--repeats',type=int,default=2)
    parser.add_argument('--domain',type=int,default=147)
    parser.add_argument('--gui',action='store_true')
    args=parser.parse_args()
    if os.name!='posix':parser.error('LINUX_WSL_REQUIRED')
    if args.replay:
        if any(v is not None for v in (args.families,args.seeds,args.global_planner,args.local_planner,args.decision,args.speed_mps)):
            parser.error('REPLAY_USES_FROZEN_CASES_NO_OVERRIDES')
        cases=load_snapshot(args.replay)
    else:
        selected=options({k:v for k,v in dict(global_planner=args.global_planner,local_planner=args.local_planner,decision=args.decision).items() if v is not None})
        families=args.families or ['open','obstacle','blocked'];seeds=args.seeds or [11,29]
        if len(families)*len(seeds)*args.repeats>40:parser.error('INVALID_OR_EXCESSIVE_PHYSICAL_MATRIX')
        cases=[physical_case(f,s,selected,speed_mps=.5 if args.speed_mps is None else args.speed_mps) for f in families for s in seeds]
    if not 0<=args.domain<=232 or not 1<=args.repeats<=4 or len(cases)*args.repeats>40:
        parser.error('INVALID_OR_EXCESSIVE_PHYSICAL_MATRIX')
    def runner(output,case):
        values=dict(case);bundle=values.pop('road_scene_bundle')
        run_case(output,values,domain=args.domain,gui=args.gui,road_scene_bundle=bundle)
    result=run_suite(args.output,cases,args.repeats,runner)
    print('physical runs:',len(result['runs']),'passed:',result['passed'])
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
