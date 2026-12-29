"""Frozen task-speed integration and transition-window acceptance; no retries."""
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

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from accept_speed_tracking import audit
from generate_transition_route import generate
from generate_smooth_route import generate as generate_smooth


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--label',default='desired-speed-20261026-final')
    parser.add_argument('--plan',default='configs/desired-speed-acceptance.json')
    parser.add_argument('--settings',default='configs/baseline-curve.json')
    parser.add_argument('--domain',default='83')
    parser.add_argument('--mpc-node',choices=['python','cpp'],default='python')
    parser.add_argument('--mpc-core',choices=['python','cpp'],default='python')
    parser.add_argument('--guard',choices=['python','cpp'],default='python')
    options=parser.parse_args()
    if Path(options.label).name!=options.label:parser.error('label must be a directory name')
    out=root/'reports'/options.label;out.mkdir(exist_ok=False)
    plan=json.loads((root/options.plan).read_text())
    plan['controller_settings']=json.loads((root/options.settings).read_text())
    plan['backends']=dict(mpc_node_implementation=options.mpc_node,mpc_core_implementation=options.mpc_core,
        actuator_implementation=options.guard)
    digest=hashlib.sha256()
    for file in sorted((root/'src/vehicle_execution').rglob('*.py')):
        digest.update(file.relative_to(root/'src/vehicle_execution').as_posix().encode());digest.update(file.read_bytes())
    plan.update(source_sha256=digest.hexdigest(),started_unix_s=time.time())
    (out/'plan.json').write_text(json.dumps(plan,indent=2))
    for name in (options.plan,options.settings):
        (out/Path(name).name).write_bytes((root/name).read_bytes())
    results=[]
    for case in plan['cases']:
        print('START '+case['name'],flush=True)
        if case['kind']=='transition':document=generate(desired_speed=case['desired_speed_mps'],sign=case['sign'])
        elif case['kind'] in ('smooth','s_bend'):
            document=generate_smooth(desired_speed=case['desired_speed_mps'],sign=case['sign'],s_bend=case['kind']=='s_bend')
        else:document=dict(frame_id='world',routes={'T':[[i/10,0] for i in range(121)]},desired_speeds_mps={'T':case['desired_speed_mps']})
        route=out/(case['name']+'.json');route.write_text(json.dumps(document))
        process=subprocess.Popen(['bash','scripts/run_gazebo.sh','--controller','baseline','--controller-config',options.settings,
            '--mpc-node',options.mpc_node,'--mpc-core',options.mpc_core,'--guard',options.guard,'--routes',str(route),'--target','T'],cwd=root,
            env=dict(os.environ,ROS_DOMAIN_ID=options.domain),start_new_session=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try:output,_=process.communicate(timeout=180)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:output,_=process.communicate(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
        (out/(case['name']+'.log')).write_text(output)
        record=dict(case=case['name'],exit_code=process.returncode,passed=False)
        try:
            directory=[line.split('=',1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')][-1]
            record['run_dir']=directory
            run=root/directory;manifest=json.loads((run/'manifest.json').read_text())
            rows=[json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
            record.update(audit(run,plan,case['kind']=='straight'));record['run_dir']=directory
            checks=record['checks']
            checks.update(execution=process.returncode==0,global_limit=manifest['config']['max_speed']==1,
                task_metadata=manifest['reference_desired_speeds_mps']==[case['desired_speed_mps']])
            computed=[r for r in rows if r['diagnostic'].get('solver_status')=='finite_candidates_optimal']
            checks['online_task_speed']=bool(computed) and all(r['diagnostic'].get('desired_speed_mps')==case['desired_speed_mps']
                and r['diagnostic'].get('desired_speed_source')=='task' for r in computed)
            if case['kind'] in ('smooth','s_bend'):
                errors=[r['observation']['vehicle_state']['speed_mps']-r['diagnostic']['target_speed_mps']
                    for r in computed if 2<=r['diagnostic']['reference_station_m']<=document['length_m']-2]
                record['tracking_window']=dict(samples=len(errors),rms_mps=math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
                    max_abs_mps=max(map(abs,errors)) if errors else None)
                checks['smooth_speed']=len(errors)>=plan['gates']['window_min_samples'] and record['tracking_window']['rms_mps']<=plan['gates']['window_rms_mps'] and record['tracking_window']['max_abs_mps']<=plan['gates']['window_max_abs_mps']
            if case['kind']=='transition':
                phases={}
                for name,bounds in plan['transition_windows'].items():
                    selected=[r for r in computed if bounds[0]<=r['diagnostic']['reference_station_m']<=bounds[1]]
                    errors=[r['observation']['vehicle_state']['speed_mps']-r['diagnostic']['target_speed_mps'] for r in selected]
                    mean=lambda values:sum(values)/len(values) if values else None
                    phases[name]=dict(samples=len(errors),rms_mps=math.sqrt(mean([e*e for e in errors])) if errors else None,
                        max_abs_mps=max(map(abs,errors)) if errors else None,
                        mean_target_mps=mean([r['diagnostic']['target_speed_mps'] for r in selected]),
                        mean_actual_mps=mean([r['observation']['vehicle_state']['speed_mps'] for r in selected]))
                    checks['speed_'+name]=len(errors)>=plan['gates']['window_min_samples'] and phases[name]['rms_mps']<=.15 and phases[name]['max_abs_mps']<=.2
                checks['target_restored']=phases['after']['mean_target_mps'] is not None and abs(phases['after']['mean_target_mps']-case['desired_speed_mps'])<1e-6
                checks['curve_reduced']=phases['curve']['mean_target_mps'] is not None and phases['curve']['mean_target_mps']<case['desired_speed_mps']
                record['phases']=phases
            record['passed']=all(checks.values())
        except (OSError,ValueError,KeyError,IndexError) as error:record['error']=str(error)
        results.append(record);(out/'results.json').write_text(json.dumps(results,indent=2));print(json.dumps(record),flush=True)
    result=dict(completed=len(results)==len(plan['cases']),passed=all(r['passed'] for r in results),results=results,plan=plan,
                default_changed=False,communication_root_closed=False,visual_verified=False)
    (out/'summary.json').write_text(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
