"""Sequential stage regressions in an isolated domain; no overwrite, persist each job."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

root=Path(__file__).resolve().parents[1]
out=root/'reports/actuator-stage-20261026'
out.mkdir(parents=True,exist_ok=False)
python=str(root/'.venv-control/bin/python')
jobs=[
 ('baseline',['scripts/run_matrix.py','--controller','baseline','--label','actuator-regression-20261026-baseline'],{}),
 ('qp_four',['scripts/run_matrix.py','--controller','qp','--label','actuator-regression-20261026-four'],{}),
 ('qp_five',['scripts/run_matrix.py','--controller','qp','--label','actuator-regression-20261026-five'],
  {'VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')}),
 ('mpc_pause',['scripts/control_fault_probe.py','--case','mpc_pause','--expect-protected-stop','--label','actuator-fault-20261026-mpc'],
  {'VEHICLE_CONTROLLER':'qp','VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')}),
 ('bridge_pause',['scripts/control_fault_probe.py','--case','bridge_pause','--expect-protected-stop','--label','actuator-fault-20261026-bridge'],
  {'VEHICLE_CONTROLLER':'qp','VEHICLE_CONTROLLER_CONFIG':str(root/'configs/qp-actuator.json')}),
 ('qp_integration',['scripts/qp_integration_checks.py','--label','actuator-integration-20261026'],{})]
results=[]
for name,args,extra in jobs:
    env=os.environ.copy();env.pop('VEHICLE_CONTROLLER_CONFIG',None);env.pop('VEHICLE_CONTROLLER',None);env.update(extra)
    start=time.monotonic()
    print('START '+name,flush=True)
    with (out/(name+'.log')).open('w') as stream:
        process=subprocess.run([python]+args,cwd=root,env=env,stdout=stream,stderr=subprocess.STDOUT)
    results.append(dict(job=name,command=[python]+args,environment_override=extra,exit_code=process.returncode,wall_s=time.monotonic()-start))
    (out/'jobs.json').write_text(json.dumps(results,indent=2))
    print(json.dumps(results[-1]),flush=True)
sys.exit(0 if all(j['exit_code']==0 for j in results) else 1)
