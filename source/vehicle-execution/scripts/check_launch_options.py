"""Actual launcher rejects unsupported combinations before starting simulation."""
import json
import os
from pathlib import Path
import subprocess
import time

root=Path(__file__).resolve().parents[1];out=root/'reports/native-node-stage-20261026/launch-options.json'
if out.exists():raise SystemExit('Refusing to overwrite launch option checks')
cases=[(['--mpc-node','cpp'],'Native MPC node requires'),
       (['--mpc-node','cpp','--mpc-core','cpp','--controller','qp'],'Native MPC node requires'),
       (['--mpc-node','unknown'],'Unknown MPC node'),
       (['--mpc-publication','unknown'],'Unknown MPC publication mode')]
results=[]
for arguments,expected in cases:
    env=os.environ.copy()
    for name in ('VEHICLE_MPC_NODE','VEHICLE_MPC_CORE','VEHICLE_CONTROLLER','VEHICLE_CONTROLLER_CONFIG','VEHICLE_MPC_PUBLICATION'):env.pop(name,None)
    env['ROS_DOMAIN_ID']='75'
    started=time.monotonic()
    process=subprocess.run(['bash',str(root/'scripts/run_gazebo.sh')]+arguments,cwd=root,env=env,capture_output=True,text=True,timeout=10)
    results.append(dict(arguments=arguments,exit_code=process.returncode,wall_s=time.monotonic()-started,
                        passed=process.returncode==2 and expected in process.stderr,
                        stdout=process.stdout,stderr=process.stderr))
report=dict(passed=all(r['passed'] for r in results),results=results)
out.write_text(json.dumps(report,indent=2));print(json.dumps(report))
raise SystemExit(0 if report['passed'] else 1)
