"""Final baseline core migration checks, parallel groups use separate domains and ports."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

p=argparse.ArgumentParser();p.add_argument('--group',choices=['matrix','integration'],required=True)
p.add_argument('--label',default='cpp-core-20261026');p.add_argument('--full-qp',action='store_true');p.add_argument('--acceptance',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];out=root/'reports'/a.label;out.mkdir(exist_ok=True)
record=out/f'jobs-{a.group}.json'
if record.exists():raise SystemExit('Refusing to overwrite stage jobs')
python=str(root/'.venv-control/bin/python')
if a.group=='matrix':
    jobs=[('default',['scripts/run_matrix.py','--label','cpp-core-20261026-default'],{}),
          ('native',['scripts/run_matrix.py','--label','cpp-core-20261026-native'],{'VEHICLE_MPC_CORE':'cpp','VEHICLE_GUARD_BACKEND':'cpp'})]
else:
    jobs=[('parity',['scripts/compare_cpp_mpc.py','--label','cpp-core-20261026-parity'],{}),
          ('mixed',['scripts/run_matrix.py','--label','cpp-core-20261026-mixed','--cases','normal_A','normal_B','normal_C'],{'VEHICLE_MPC_CORE':'cpp'}),
          ('qp_four',['scripts/run_matrix.py','--controller','qp','--label','cpp-core-20261026-qp-four','--cases','normal_A','normal_B','normal_C'],{}),
          ('qp_five',['scripts/run_matrix.py','--controller','qp','--label','cpp-core-20261026-qp-five','--cases','normal_A','normal_B','normal_C'],{'VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')}),
          ('mpc_pause',['scripts/control_fault_probe.py','--case','mpc_pause','--expect-protected-stop','--label','cpp-core-20261026-mpc-pause'],{'VEHICLE_MPC_CORE':'cpp','VEHICLE_GUARD_BACKEND':'cpp'}),
          ('bridge_pause',['scripts/control_fault_probe.py','--case','bridge_pause','--expect-protected-stop','--label','cpp-core-20261026-bridge-pause'],{'VEHICLE_MPC_CORE':'cpp','VEHICLE_GUARD_BACKEND':'cpp'}),
          ('http',['scripts/api_smoke.py','--external-reference','--label','cpp-core-20261026-http'],{'VEHICLE_MPC_CORE':'cpp','VEHICLE_GUARD_BACKEND':'cpp'})]
if a.full_qp:
    for name,args,extra in jobs:
        if name in ('qp_four','qp_five'):
            del args[args.index('--cases'):]
if a.acceptance and a.group=='integration':
    jobs.append(('acceptance',['scripts/accept_control.py','--plan',str(root/'configs/actuator-acceptance.json'),
                  '--label',a.label+'-acceptance'],{'VEHICLE_GUARD_BACKEND':'cpp'}))
results=[]
for name,args,extra in jobs:
    args=[value.replace('cpp-core-20261026',a.label) for value in args]
    env=os.environ.copy()
    for key in ['VEHICLE_MPC_CORE','VEHICLE_GUARD_BACKEND','VEHICLE_CONTROLLER_CONFIG','VEHICLE_CONTROLLER']:env.pop(key,None)
    env.update(extra);start=time.monotonic();print('START '+name,flush=True)
    with (out/(name+'.log')).open('w') as stream:
        process=subprocess.run([python]+args,cwd=root,env=env,stdout=stream,stderr=subprocess.STDOUT)
    results.append(dict(job=name,exit_code=process.returncode,wall_s=time.monotonic()-start,command=[python]+args,environment_override=extra))
    record.write_text(json.dumps(results,indent=2));print(json.dumps(results[-1]),flush=True)
sys.exit(0 if all(j['exit_code']==0 for j in results) else 1)
