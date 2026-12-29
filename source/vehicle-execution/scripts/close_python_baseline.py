"""One frozen Python closeout batch; complete all listed stages, no retries."""
import hashlib
import argparse
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import time
import zipfile

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--label',default='python-closeout-20261026')
options=parser.parse_args();label=options.label
if not re.fullmatch(r'[A-Za-z0-9_-]+',label):parser.error('label must be a directory name')
out=root/'reports'/label;out.mkdir(exist_ok=True)
if (out/'final-plan.json').exists():raise SystemExit('CLOSEOUT_ALREADY_STARTED')
digest=hashlib.sha256()
for p in sorted((root/'src/vehicle_execution').rglob('*.py')):
    digest.update(p.relative_to(root/'src/vehicle_execution').as_posix().encode());digest.update(p.read_bytes())
settings='configs/baseline-recovery-dynamic.json'
stages=[]
for i in (1,2):
    stages.append((f'default-{i}',['python3','scripts/run_matrix.py','--label',f'{label}-default-{i}',
        '--cases','normal_A','normal_B','normal_C'],False))
stages.append(('speed',['python3','scripts/accept_desired_speed.py','--plan','configs/exit-recovery-acceptance.json',
    '--settings',settings,'--label',f'{label}-speed','--domain','90'],False))
for fault in ('mpc_pause','bridge_pause'):
    stages.append((fault,['bash','scripts/with_ros.sh','python3','scripts/control_fault_probe.py','--case',fault,
        '--label',f'{label}-{fault}','--expect-protected-stop'],True))
stages.append(('api',['python3','scripts/probe_desired_speed_api.py','--label',f'{label}-api',
    '--settings',settings],False))
plan=dict(started_unix_s=time.time(),source_sha256=digest.hexdigest(),default_settings={},
    dispatch_policy='immediate_compute_then_exact_stamp_tf_retry',
    dynamic_settings=json.loads((root/settings).read_text()),stages=[dict(name=n,command=c) for n,c,_ in stages],
    gates=dict(lateral_rms_m=.06,lateral_max_m=.15,round_trip_strict_s=.08,
        speed_window_rms_mps=.15,speed_window_max_abs_mps=.2,terminal_abs_error_m=.2,
        overshoot_m=.1,final_speed_mps=.05),visual_acceptance='separate actual current-version RViz inspection',
    excluded=['experimental envelope','S bends','higher speed','large offset','C++ migration'],
    policy='Each listed stage runs once. Preserve all failures; no pass-until-success retries.')
(out/'final-plan.json').write_text(json.dumps(plan,indent=2))
with zipfile.ZipFile(out/'frozen-source.zip','x',zipfile.ZIP_DEFLATED) as archive:
    for folder in ('src','tests','scripts','configs'):
        for p in (root/folder).rglob('*'):
            if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc':archive.write(p,p.relative_to(root))
results=[]
for name,command,dynamic in stages:
    print('START '+name,flush=True)
    env=os.environ.copy()
    for key in ('VEHICLE_CONTROLLER_CONFIG','VEHICLE_MPC_NODE','VEHICLE_MPC_CORE','VEHICLE_GUARD_BACKEND',
                'RMW_FASTRTPS_PUBLICATION_MODE','RMW_FASTRTPS_USE_QOS_FROM_XML','FASTDDS_BUILTIN_TRANSPORTS',
                'FASTDDS_DEFAULT_PROFILES_FILE','FASTRTPS_DEFAULT_PROFILES_FILE'):
        env.pop(key,None)
    env['ROS_DOMAIN_ID']='90'
    if dynamic:env['VEHICLE_CONTROLLER_CONFIG']=str(root/settings)
    with (out/(name+'-console.log')).open('w') as log:
        code=subprocess.run(command,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    results.append(dict(stage=name,exit_code=code))
    (out/'stage-results.json').write_text(json.dumps(results,indent=2));print(json.dumps(results[-1]),flush=True)
with (out/'process-audit.txt').open('w') as log:subprocess.run(['python3','scripts/check_processes.py'],cwd=root,stdout=log,check=True)
sys.exit(0 if all(r['exit_code']==0 for r in results) else 1)
