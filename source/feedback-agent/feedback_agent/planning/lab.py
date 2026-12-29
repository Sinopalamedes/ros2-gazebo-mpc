"""Seeded offline planning experiments. No motion I/O, training or execution permission.

Replay uses the complete immutable input, not regeneration from a seed. Wall-clock
search deadlines can still change outcomes; hashes expose that, never hide it.
"""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import platform
import random
import time

from .geometry import digest, validate_candidate
from .navigation import plan, options, ALGORITHMS

FAMILIES = ('open', 'obstacle', 'double-obstacle', 'narrow', 'blocked', 'bend')
VERSION = 'p2-planning-lab-2'


def make_case(family, seed):
    if family not in FAMILIES or type(seed) is not int or not 0 <= seed < 2**32:
        raise ValueError('INVALID_LAB_CASE')
    rng = random.Random(seed)
    resolution, origin = .25, [-3., -5.]
    cells = [[0]*64 for _ in range(48)]
    start = [0., rng.uniform(-.3, .3), rng.uniform(-.05, .05)]
    goal = [rng.uniform(7.5, 9.), rng.uniform(1.5, 3.)]
    boxes = []
    if family in ('obstacle', 'double-obstacle'):
        boxes.append([rng.uniform(3.5, 4.5), rng.uniform(.5, 1.5), rng.uniform(.5, 1.), rng.uniform(.5, 1.)])
        if family == 'double-obstacle': boxes.append([6., 2.7, .6, .6])
    elif family == 'blocked': boxes.append([4., 1., .5, 14.])
    elif family == 'narrow':
        start, goal = [0., 0., 0.], [9., 0.]
        width=2.+.5*(seed%4)
        boxes = [[5., -3.5, 14., 7.-width], [5., 3.5, 14., 7.-width]]
    elif family == 'bend':
        goal = [8., rng.uniform(3., 4.)]
        boxes = [[6., -2., 8., 3.]]
    for j, row in enumerate(cells):
        for i in range(len(row)):
            x, y = origin[0]+i*resolution, origin[1]+j*resolution
            if any(x <= cx+w/2 and x+resolution >= cx-w/2 and
                   y <= cy+h/2 and y+resolution >= cy-h/2 for cx,cy,w,h in boxes): row[i] = 1
    grid = dict(schema_version='p2-grid-0.1', map_id='lab-'+family, revision=VERSION,
                frame_id='world', resolution_m=resolution, origin_xy_m=origin, cells=cells)
    # Explicit engineering fixture; real execution must use its measured profile.
    vehicle = dict(schema_version='p2-vehicle-geometry-0.1', profile_id='lab-baseline', revision='1',
                   frame_id='world', reference_point='rear_axle', front_m=1.21, rear_m=.21,
                   half_width_m=.61, tracking_margin_m=.25, minimum_turning_radius_m=2.5,
                   source='explicit offline fixture; not deployment discovery')
    return dict(schema_version=VERSION, family=family, seed=seed, map=grid, vehicle=vehicle,
                start_pose=start, goal_xy_m=goal, obstacles_xywh_m=boxes,
                source='synthetic known static occupancy, not sensor observations',
                expected='not_found' if family == 'blocked' else 'candidate_or_explicit_failure')


def distance(point, line):
    best = math.inf
    for a,b in zip(line,line[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]; denominator=dx*dx+dy*dy
        t=0. if denominator == 0 else max(0.,min(1.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/denominator))
        best=min(best,math.hypot(point[0]-a[0]-t*dx,point[1]-a[1]-t*dy))
    return best


def path_metrics(poses, guide):
    if len(poses)<2 or len(guide)<2: return {}
    deviations=[distance(p,guide) for p in poses]
    steps=[math.dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:])]
    curvature=[math.remainder(b[2]-a[2],2*math.pi)/d for a,b,d in zip(poses,poses[1:],steps) if d>1e-9]
    length=sum(steps); guide_length=sum(math.dist(a[:2],b[:2]) for a,b in zip(guide,guide[1:]))
    return dict(length_m=length, guide_length_m=guide_length,
                length_ratio=length/guide_length if guide_length else None,
                guide_rms_m=math.sqrt(sum(v*v for v in deviations)/len(deviations)),
                guide_max_m=max(deviations), curvature_max_per_m=max(map(abs,curvature),default=0.),
                curvature_total_variation_per_m=sum(abs(a-b) for a,b in zip(curvature,curvature[1:])),
                scope='local samples to global polyline; full same endpoint horizon; geometric, not P1 tracking')


def evaluate(document):
    selected=options(document.get('selection'))
    began=time.monotonic()
    result=plan(document['map'],document['vehicle'],document['start_pose'],document['goal_xy_m'],selected)
    local=result.get('local_plan') or {}; poses=local.get('poses') or []
    check=None
    if poses:
        check=validate_candidate(dict(schema_version='p2-path-check-0.1',map=document['map'],vehicle=document['vehicle'],
                                     start_pose=document['start_pose'],goal_xy_m=document['goal_xy_m'],poses=poses))
    return dict(input_sha256=digest(document), selection=selected,status=result['status'],reason=result['reason'],
                elapsed_s=time.monotonic()-began, path_sha256=digest(poses),
                geometry_valid=check is not None and check['status']=='valid',
                metrics=path_metrics(poses,result['global_plan'].get('poses',[])),
                result=result, execution_authorized=False)


def replay(path):
    return evaluate(json.loads(Path(path).read_text(encoding='utf-8')))


def save(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def run_matrix(output, families, seeds, *, repeats=2, selections=None):
    families=list(families);seeds=list(seeds)
    if not families or not seeds or type(repeats) is not int or not 1<=repeats<=10:
        raise ValueError('INVALID_LAB_MATRIX')
    selections=selections or [dict(global_planner=g,local_planner=l,decision=d)
        for g,l,d in itertools.product(ALGORITHMS['global_planners'],ALGORITHMS['local_planners'],ALGORITHMS['decisions'])]
    # Validate and freeze all inputs before any planner runs.
    if len(families)*len(seeds)*len(selections)*repeats>2000: raise ValueError('LAB_RUN_LIMIT')
    documents=[dict(make_case(f,s),selection=options(selection)) for f,s,selection in itertools.product(families,seeds,selections)]
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    inputs=output/'inputs';inputs.mkdir();results=output/'results';results.mkdir()
    source={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')}
    save(output/'manifest.json',dict(schema_version=VERSION, families=families,seeds=seeds,repeats=repeats,
        selections=selections, python=platform.python_version(),platform=platform.platform(),source_sha256=source,
        source_hash_encoding='raw file bytes',source_scope='planning package Python files; no motion runtime',
        gates=dict(independent_geometry='valid for every found candidate', blocked='no candidate',
                   repeatability='same input/status/path hash; no bitwise timing guarantee'),
        no_training=True,no_motion=True))
    for index,document in enumerate(documents): save(inputs/f'{index:04d}.json',document)
    rows=[]
    for index,document in enumerate(documents):
        for repeat in range(repeats):
            try: value=evaluate(document)
            except Exception as error:
                value=dict(input_sha256=digest(document),status='error',reason=type(error).__name__+': '+str(error),
                           path_sha256=None,geometry_valid=False,metrics={})
            save(results/f'{index:04d}-{repeat+1:02d}.json',value)
            row={k:v for k,v in value.items() if k!='result'}
            row.update(case_index=index,family=document['family'],seed=document['seed'],repeat=repeat+1,
                       selection=document['selection'],
                       input_file=f'inputs/{index:04d}.json',result_file=f'results/{index:04d}-{repeat+1:02d}.json')
            rows.append(row);save(output/'progress.json',rows)
    comparisons=[]
    for index,document in enumerate(documents):
        group=[r for r in rows if r['case_index']==index]
        comparisons.append(dict(case_index=index, repeated=repeats>=2,
            identical_outcome=len({(r['status'],r['reason'],r['path_sha256']) for r in group})==1))
    summary=dict(schema_version=VERSION,runs=rows,comparisons=comparisons,
                 safety_passed=all(r['status']!='error' and (r['status']!='found' or r['geometry_valid']) and
                                   (r['family']!='blocked' or r['status']=='not_found') for r in rows),
                 found=sum(r['status']=='found' for r in rows),failures=sum(r['status']!='found' for r in rows),
                 bitwise_determinism_claimed=False, execution_authorized=False)
    save(output/'summary.json',summary)
    from .lab_report import write_report
    write_report(output,summary)
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--families',nargs='+',choices=FAMILIES,default=list(FAMILIES))
    parser.add_argument('--seeds',nargs='+',type=int,default=[11,29])
    parser.add_argument('--repeats',type=int,default=2)
    parser.add_argument('--replay',type=Path)
    args=parser.parse_args()
    if args.replay:
        args.output.mkdir(parents=True,exist_ok=False);value=replay(args.replay);save(args.output/'replay.json',value)
        print(json.dumps({k:v for k,v in value.items() if k not in ('result','metrics')}))
    else:
        value=run_matrix(args.output,args.families,args.seeds,repeats=args.repeats)
        print(json.dumps(dict(runs=len(value['runs']),found=value['found'],failures=value['failures'],safety_passed=value['safety_passed'])))


if __name__=='__main__': main()
