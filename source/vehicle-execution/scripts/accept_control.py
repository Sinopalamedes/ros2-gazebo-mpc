"""Run a frozen independent acceptance plan; strict gates and immutable evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import zipfile

from audit_control_run import analyze

ROOT=Path(__file__).resolve().parents[1]


def digest():
    h=hashlib.sha256()
    package=ROOT/'src/vehicle_execution'
    for f in sorted(package.rglob('*.py')):
        h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
    return h.hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--plan',required=True);parser.add_argument('--label',required=True)
    a=parser.parse_args();plan=json.loads(Path(a.plan).read_text())
    out=ROOT/'reports'/a.label;out.mkdir(parents=True,exist_ok=False)
    (out/'plan.json').write_text(json.dumps(plan,indent=2))
    start_hash=digest();(out/'source-sha256.txt').write_text(start_hash)
    with zipfile.ZipFile(out/'source.zip','x',zipfile.ZIP_DEFLATED) as z:
        for folder in ['src','scripts','tests','configs','description']:
            for f in (ROOT/folder).rglob('*'):
                if f.is_file() and '__pycache__' not in f.parts:z.write(f,f.relative_to(ROOT))
    results=[]
    for case in plan['cases']:
        for controller in plan['controllers']:
            for repeat in range(plan['repeats']):
                name=f"{case['name']}-{controller['name']}-{repeat+1}"
                routes=out/(name+'-routes.json')
                routes.write_text(json.dumps(dict(frame_id='world',routes={'acceptance':case['points']})))
                settings=out/(name+'-settings.json');settings.write_text(json.dumps(controller['settings']))
                command=['bash',str(ROOT/'scripts/run_gazebo.sh'),'--controller','qp','--controller-config',str(settings),
                    '--routes',str(routes),'--target','acceptance','--xacro',f"max_speed:={case['speed_mps']}"]
                process=subprocess.Popen(command,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
                try:output,_=process.communicate(timeout=210)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try:output,_=process.communicate(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
                (out/(name+'.log')).write_text(output)
                runs=[line.split('=',1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')]
                result=dict(name=name,case=case['name'],controller=controller['name'],exit_code=process.returncode,passed=False)
                if runs:
                    run=ROOT/runs[-1];audit=analyze(run);report=json.loads((run/'report.json').read_text())
                    manifest=json.loads((run/'manifest.json').read_text())
                    rows=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
                    gate=plan['gates'][case['gate']]
                    runtime=Path(manifest['runtime_dir']);cleanup=json.loads((runtime/'cleanup.json').read_text())
                    cfg=manifest['config'];previous=0.;bounds=True
                    for row in rows:
                        control=row['control'];delta=control['steer_rad']
                        bounds &= (abs(control['acceleration_mps2'])<=cfg['max_accel']+1e-9 and abs(delta)<=cfg['max_steer']+1e-9
                            and abs(delta-previous)<=cfg['steer_rate']*cfg['dt']+1e-9)
                        previous=delta
                    coverage=report['aligned_joint_samples']/max(1,report['samples'])
                    timings=[r['diagnostic']['control_round_trip_s'] for r in rows if 'control_round_trip_s' in r['diagnostic']]
                    result.update(run_dir=runs[-1],lateral_rms_m=audit['lateral_rms_m'],lateral_max_m=audit['lateral_max_m'],
                        stopped=audit['stop_verified'],status=audit['status'],source_sha256=manifest['source_sha256'],
                        feedback_coverage=coverage,max_round_trip_s=max(timings,default=None),
                        constraint_bounds=bool(bounds),cleanup=cleanup,
                        gates=dict(execution=process.returncode==0 and audit['status']['state']=='succeeded' and audit['stop_verified'],
                            tracking=audit['lateral_rms_m']<=gate['rms_m'] and audit['lateral_max_m']<=gate['max_m'],
                            metrics=audit['online_offline_max_delta_m']<1e-10,
                            feedback=coverage>=plan['min_feedback_coverage'],
                            timing=bool(timings) and max(timings)<plan['max_round_trip_s'],
                            source=manifest['source_sha256']==start_hash and digest()==start_hash,
                            bounds=bool(bounds),cleanup=not cleanup.get('remaining_pids',cleanup.get('remaining',[]))))
                    result['passed']=all(result['gates'].values())
                results.append(result)
                (out/'results.json').write_text(json.dumps(results,indent=2))
                print(json.dumps({k:v for k,v in result.items() if k in ('name','passed','lateral_rms_m','max_round_trip_s','gates')}),flush=True)
    mandatory={c['name'] for c in plan['controllers'] if c['required']}
    summary=dict(passed=all(r['passed'] for r in results if r['controller'] in mandatory),
        source_sha256=start_hash,source_unchanged=digest()==start_hash,case_count=len(results),results=results,
        scope=plan['scope'],interpretation='Comparator failures remain visible; only declared required controllers determine acceptance')
    summary['passed'] &= summary['source_unchanged']
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    raise SystemExit(0 if summary['passed'] else 1)


if __name__=='__main__':main()
