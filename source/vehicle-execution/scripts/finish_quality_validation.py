"""Sequential final checks, preserving independent job logs and nonzero results."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[1]
destination = root/'reports/control-quality-20261026-final'
destination.mkdir(parents=True, exist_ok=False)
environment = os.environ.copy()
environment['ROS_DOMAIN_ID'] = '74'
python = str(root/'.venv-control/bin/python')
jobs = [
    ('unit', ['bash','scripts/control_tests.sh']),
    ('math03', [python,'scripts/compare_controllers.py','--label','control-quality-20261026-math03','--max-speed','0.3']),
    ('extra_confirmation', [python,'scripts/quality_holdout.py','--label','control-quality-20261026-extra','--extra']),
    ('recovery_confirmation', [python,'scripts/quality_holdout.py','--label','control-quality-20261026-scheduled']),
    ('baseline', [python,'scripts/run_matrix.py','--controller','baseline','--label','control-quality-20261026-baseline-final']),
    ('qp', [python,'scripts/run_matrix.py','--controller','qp','--label','control-quality-20261026-qp-final']),
    ('baseline_repeat', [python,'scripts/run_matrix.py','--controller','baseline','--label','control-quality-20261026-baseline-repeat','--cases','normal_C','timeout']),
    ('qp_repeat', [python,'scripts/run_matrix.py','--controller','qp','--label','control-quality-20261026-qp-repeat','--cases','normal_C','timeout']),
    ('physical_repeat', [python,'scripts/quality_gazebo.py','--label','control-quality-20261026-physical-repeat','--cases','offset_qp','offset_mirror_qp']),
    ('mpc_pause', [python,'scripts/control_fault_probe.py','--case','mpc_pause','--label','control-quality-20261026-mpc-pause','--expect-protected-stop']),
    ('bridge_pause', [python,'scripts/control_fault_probe.py','--case','bridge_pause','--label','control-quality-20261026-bridge-pause','--expect-protected-stop']),
    ('qp_integration', [python,'scripts/qp_integration_checks.py','--label','control-quality-20261026-integration']),
    ('http_qp', [python,'scripts/api_smoke.py','--controller','qp','--external-reference','--label','control-quality-20261026-api']),
]
results = []
for name, command in jobs:
    print('START '+name,flush=True)
    started = time.monotonic()
    with (destination/(name+'.log')).open('w') as stream:
        result = subprocess.run(command,cwd=root,env=environment,stdout=stream,stderr=subprocess.STDOUT)
    entry = dict(job=name,command=command,exit_code=result.returncode,wall_s=time.monotonic()-started)
    results.append(entry)
    (destination/'jobs.json').write_text(json.dumps(results,indent=2))
    if name=='unit':
        shutil.copyfile(root/'reports/unit-tests-linux.txt',destination/'unit-tests-linux.txt')
    print(json.dumps(entry),flush=True)
raise SystemExit(0 if all(r['exit_code']==0 for r in results) else 1)
