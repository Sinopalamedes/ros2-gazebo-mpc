"""Isolated native backend matrix/integration jobs; persist failures and continue independent jobs."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

p=argparse.ArgumentParser();p.add_argument('--group',choices=['matrix','integration'],required=True);a=p.parse_args()
root=Path(__file__).resolve().parents[1];out=root/'reports/cpp-guard-20261026';out.mkdir(exist_ok=True)
record=out/f'jobs-{a.group}.json'
if record.exists():raise SystemExit('Refusing to overwrite stage jobs')
python=str(root/'.venv-control/bin/python')
if a.group=='matrix':
    jobs=[(mode,['scripts/run_matrix.py','--controller',backend,'--label',f'cpp-guard-20261026-{mode}'],
           {'VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')} if mode=='five' else {})
          for mode,backend in [('baseline','baseline'),('four','qp'),('five','qp')]]
else:
    jobs=[(case,['scripts/control_fault_probe.py','--case',case,'--expect-protected-stop','--label',f'cpp-guard-20261026-{case}'],{})
           for case in ['mpc_pause','bad_result','bridge_pause','duplicate_observation']]
    plan=json.loads((root/'configs/actuator-acceptance.json').read_text());plan['repeats']=1
    planpath=out/'native-acceptance.json';planpath.write_text(json.dumps(plan,indent=2))
    jobs += [('lifecycle',['scripts/control_lifecycle_probe.py','--label','cpp-guard-20261026-lifecycle'],{}),
             ('http',['scripts/api_smoke.py','--controller','qp','--external-reference','--label','cpp-guard-20261026-http'],
              {'VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')}),
             ('acceptance',['scripts/accept_control.py','--plan',str(planpath),'--label','cpp-guard-20261026-acceptance'],{})]
results=[]
for name,args,extra in jobs:
    env=os.environ.copy();env.pop('VEHICLE_CONTROLLER_CONFIG',None);env.pop('VEHICLE_CONTROLLER',None)
    env['VEHICLE_GUARD_BACKEND']='cpp';env.update(extra)
    start=time.monotonic();print('START '+name,flush=True)
    with (out/(name+'.log')).open('w') as stream:
        process=subprocess.run([python]+args,cwd=root,env=env,stdout=stream,stderr=subprocess.STDOUT)
    results.append(dict(job=name,exit_code=process.returncode,wall_s=time.monotonic()-start,command=[python]+args,environment_override=extra))
    record.write_text(json.dumps(results,indent=2));print(json.dumps(results[-1]),flush=True)
sys.exit(0 if all(j['exit_code']==0 for j in results) else 1)
