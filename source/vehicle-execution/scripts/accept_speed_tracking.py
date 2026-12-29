"""Frozen eight normal tasks plus six abnormal tasks; no retry-until-pass."""
import hashlib
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from vehicle_execution.control.longitudinal_metrics import summarize
from vehicle_execution.control.metrics import project_path
from audit_control_run import analyze


def audit(run, plan, straight=False):
    manifest = json.loads((run/'manifest.json').read_text())
    rows = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
    path = manifest['reference_paths'][0]
    metrics = summarize(rows, path, manifest['config'])
    old = analyze(run)
    gates = plan['gates']
    checks = {key: metrics[key] <= gates[key] for key in ('terminal_abs_error_m','max_overshoot_m','final_speed_mps')}
    checks.update(stopped=old['stop_verified'], succeeded=old['status']['state']=='succeeded',
        lateral=old['lateral_rms_m']<=gates['nominal_lateral_rms_m'] and old['lateral_max_m']<=gates['nominal_lateral_max_m'],
        timing=old['timing']['control_round_trip_s']['max_s'] is not None and old['timing']['control_round_trip_s']['max_s']<gates['round_trip_s'],
        candidate=manifest['controller_settings']==plan.get('controller_settings',{'reference_mode':'arc_length'}),
        backend=all(manifest[k]['backend']==plan.get('backends',{}).get(k,'python') for k in ('actuator_implementation','mpc_core_implementation','mpc_node_implementation')),
        source=manifest['source_sha256']==plan['source_sha256'])
    # Spatial window is fixed BEFORE runs and never selects by achieved speed.
    selected=[]
    bounds=plan['speed_window_station_m'] if straight else plan.get('normal_speed_window_station_m')
    if bounds:
        for row in rows:
            state = row['observation']['vehicle_state']
            station = project_path(state['x_m'],state['y_m'],path)[0]
            if bounds[0] <= station <= bounds[1]:
                # Failed/expired solves have no speed objective. Keep task failure
                # in the execution gates; an undefined error is not a zero sample.
                target=row['diagnostic'].get('target_speed_mps')
                if target is not None:selected.append(state['speed_mps']-target)
        window=dict(samples=len(selected), rms_mps=math.sqrt(sum(e*e for e in selected)/len(selected)) if selected else None,
                    max_abs_mps=max(map(abs,selected)) if selected else None)
        checks.update(window_samples=len(selected)>=gates['window_min_samples'],
            window_rms=window['rms_mps'] is not None and window['rms_mps']<=gates['window_rms_mps'],
            window_max=window['max_abs_mps'] is not None and window['max_abs_mps']<=gates['window_max_abs_mps'])
    else:
        window=None
    checks['cleanup']=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids']
    if plan.get('controller_settings',{}).get('steering_prediction')=='first_order':
        valid=[r for r in rows if r['diagnostic'].get('steering_feedback',{}).get('valid')]
        checks['feedback_coverage']=bool(rows) and len(valid)/len(rows)>=.95
        checks['feedback_causal_age']=bool(valid) and all(0<=r['diagnostic']['steering_feedback']['age_s']<=.075 for r in valid)
        computed=[r for r in rows if r['diagnostic'].get('solver_status')=='finite_candidates_optimal']
        checks['dynamic_prediction']=bool(computed) and all(r['diagnostic'].get('steering_prediction')=='first_order'
            and r['diagnostic'].get('prediction_initial_steer_rad') is not None for r in computed)
    return dict(metrics=metrics,window=window,checks=checks,lateral_rms_m=old['lateral_rms_m'],
                lateral_max_m=old['lateral_max_m'],timing=old['timing']['control_round_trip_s'],passed=all(checks.values()))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--plan',default='configs/speed-tracking-acceptance.json')
    parser.add_argument('--settings',default='configs/baseline-arc.json')
    parser.add_argument('--label',default='speed-tracking-acceptance-20261026')
    parser.add_argument('--domain',default='78')
    options=parser.parse_args()
    if Path(options.label).name!=options.label:parser.error('label must be a directory name')
    out=root/'reports'/options.label
    out.mkdir(exist_ok=False)
    plan=json.loads((root/options.plan).read_text())
    plan['controller_settings']=json.loads((root/options.settings).read_text())
    digest=hashlib.sha256()
    for file in sorted((root/'src/vehicle_execution').rglob('*.py')):
        digest.update(file.relative_to(root/'src/vehicle_execution').as_posix().encode());digest.update(file.read_bytes())
    plan['source_sha256']=digest.hexdigest()
    plan['started_unix_s']=time.time()
    for name in (options.plan,options.settings):
        data=(root/name).read_bytes();(out/Path(name).name).write_bytes(data)
    (out/'plan.json').write_text(json.dumps(plan,indent=2))
    cases=[]
    for repeat in range(plan['repetitions']):
        cases += [(f'{repeat+1}-{target}', ['--target',target],False) for target in plan['targets']]
    for spacing in plan['straight_spacings_m']:
        count=round(plan['straight_length_m']/spacing)
        route=out/f'straight-{spacing}.json'
        route.write_text(json.dumps(dict(frame_id='world',routes={'S':[[i*spacing,0] for i in range(count+1)]})))
        cases.append((f'straight-{spacing}',['--routes',str(route),'--target','S'],True))
    for case in plan.get('curve_cases',[]):
        radius,sign,count=case['radius_m'],case['sign'],case['samples']
        route=out/(case['name']+'.json')
        points=[[radius*math.sin(i*math.pi/2/count),sign*radius*(1-math.cos(i*math.pi/2/count))] for i in range(count+1)]
        route.write_text(json.dumps(dict(frame_id='world',routes={'H':points})))
        cases.append((case['name'],['--routes',str(route),'--target','H'],False))
    cases += [(name,['--scenario',name],False) for name in plan['fault_cases']]
    results=[]
    for name,args,straight in cases:
        print('START '+name,flush=True)
        command=['bash','scripts/run_gazebo.sh','--controller','baseline','--controller-config',options.settings,
                 '--mpc-core','python','--mpc-node','python','--guard','python','--xacro','max_speed:=1.0']+args
        process=subprocess.Popen(command,cwd=root,env=dict(os.environ,ROS_DOMAIN_ID=options.domain),start_new_session=True,
                                 stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try: output,_=process.communicate(timeout=180)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try: output,_=process.communicate(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
        (out/(name+'.log')).write_text(output)
        record=dict(case=name,exit_code=process.returncode,passed=False)
        try:
            directory=[line.split('=',1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')][-1]
            record['run_dir']=directory
            if name not in plan['fault_cases']:
                record.update(audit(root/directory,plan,straight))
                record['passed'] &= process.returncode==0
            else:
                report=json.loads((root/directory/'report.json').read_text())
                manifest=json.loads((root/directory/'manifest.json').read_text())
                checks=dict(expected_runner=process.returncode==0,stopped=report['stop_verified'],
                    source=manifest['source_sha256']==plan['source_sha256'],candidate=manifest['controller_settings']==plan['controller_settings'],
                    cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
                record.update(checks=checks,status=report['status'],passed=all(checks.values()))
        except (ValueError,KeyError,IndexError,OSError) as error:
            record['error']=str(error)
        results.append(record);(out/'results.json').write_text(json.dumps(results,indent=2))
        print(json.dumps(record),flush=True)
    result=dict(completed=len(results)==len(cases),passed=all(r['passed'] for r in results),results=results,plan=plan,
                default_changed=False,communication_issues_closed=False,visual_verified=False)
    (out/'summary.json').write_text(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
