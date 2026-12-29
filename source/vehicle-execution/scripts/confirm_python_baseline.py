"""Fixed 12-cold-start nominal Python baseline confirmation; no run-until-pass retries."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from audit_control_run import analyze

root=Path(__file__).resolve().parents[1];out=root/'reports/python-baseline-20261026';out.mkdir(exist_ok=False)
package=root/'src/vehicle_execution';h=hashlib.sha256()
for f in sorted(package.rglob('*.py')):h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
plan=dict(source_sha256=h.hexdigest(),repetitions=4,targets=['A','B','C'],controller='baseline',node='python',core='python',guard='python',
          transport='inherit',max_speed_mps=1.,budget_s=.08,normal_rms_m=.06,normal_max_m=.15,
          interpretation='Nominal supplied routes only; finite development confirmation, not hard-real-time or all-QP acceptance')
(out/'plan.json').write_text(json.dumps(plan,indent=2));results=[]
for repetition in range(1,5):
    for target in plan['targets']:
        name=f'{repetition}-{target}';env=dict(os.environ,ROS_DOMAIN_ID='74');print('START '+name,flush=True)
        started=time.monotonic();process=subprocess.Popen(['bash','scripts/run_python_baseline.sh','--target',target],cwd=root,env=env,
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
        try:output,_=process.communicate(timeout=180)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:output,_=process.communicate(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
        (out/(name+'.log')).write_text(output)
        directories=[line.split('=',1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')]
        record=dict(repetition=repetition,target=target,exit_code=process.returncode,wall_s=time.monotonic()-started,passed=False)
        if directories:
            run=root/directories[-1];manifest=json.loads((run/'manifest.json').read_text());audit=analyze(run);runtime=Path(manifest['runtime_dir'])
            backend=all(manifest[k]['backend']=='python' for k in ('actuator_implementation','mpc_core_implementation','mpc_node_implementation'))
            maximum=audit['timing']['control_round_trip_s']['max_s']
            checks=dict(execution=process.returncode==0 and audit['status']['state']=='succeeded',stopped=audit['stop_verified'],
                quality=audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15,
                timing=maximum is not None and maximum<.08,metrics=audit['online_offline_max_delta_m']<1e-10,
                backend=backend,source=manifest['source_sha256']==plan['source_sha256'],max_speed=manifest['config']['max_speed']==1.,
                cleanup=not json.loads((runtime/'cleanup.json').read_text())['remaining_pids'])
            record.update(run_dir=directories[-1],tests=checks,passed=all(checks.values()),rms_m=audit['lateral_rms_m'],
                          lateral_max_m=audit['lateral_max_m'],max_round_trip_s=maximum)
        results.append(record);(out/'results.json').write_text(json.dumps(results,indent=2));print(json.dumps(record),flush=True)
result=dict(completed=len(results)==12,passed=all(r['passed'] for r in results),results=results,plan=plan)
(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(dict(completed=result['completed'],passed=result['passed'])))
