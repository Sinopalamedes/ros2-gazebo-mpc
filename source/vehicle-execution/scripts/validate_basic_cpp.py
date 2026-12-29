"""Fixed basic native-backend acceptance, original gates, no hidden retries."""
import hashlib,json,os,signal,subprocess,time
from pathlib import Path
root=Path(__file__).resolve().parents[1];out=root/'reports/native-parity-20261026'
if (out/'basic-plan.json').exists():raise SystemExit('BASIC_VALIDATION_ALREADY_STARTED')
settings='configs/baseline-recovery-dynamic.json'
cpp=dict(VEHICLE_MPC_NODE='cpp',VEHICLE_MPC_CORE='cpp',VEHICLE_GUARD_BACKEND='cpp')
python=dict(VEHICLE_MPC_NODE='python',VEHICLE_MPC_CORE='python',VEHICLE_GUARD_BACKEND='python')
matrix=lambda label,cases,controller='baseline':['python3','scripts/run_matrix.py','--label',label,'--controller',controller,'--cases',*cases]
stages=[]
for i in (1,2):stages.append((f'default-{i}',matrix(f'native-parity-20261026-default-{i}',['normal_A','normal_B','normal_C']),cpp,750))
stages.append(('dynamic',['python3','scripts/accept_desired_speed.py','--plan','configs/exit-recovery-acceptance.json',
    '--settings',settings,'--label','native-parity-20261026-dynamic','--domain','94',
    '--mpc-node','cpp','--mpc-core','cpp','--guard','cpp'],cpp,1600))
stages.append(('mixed',matrix('native-parity-20261026-mixed',['normal_B']),
    dict(cpp,VEHICLE_MPC_NODE='python',VEHICLE_CONTROLLER_CONFIG=str(root/settings)),250))
stages.append(('python',matrix('native-parity-20261026-python',['normal_A','normal_B','normal_C']),python,750))
stages.append(('qp',matrix('native-parity-20261026-qp',['normal_B'],'qp'),python,250))
for fault in ('mpc_pause','bridge_pause'):
    stages.append((fault,['bash','scripts/with_ros.sh','python3','scripts/control_fault_probe.py','--case',fault,
        '--label','native-parity-20261026-'+fault,'--expect-protected-stop'],dict(cpp,VEHICLE_CONTROLLER_CONFIG=str(root/settings)),300))
stages.append(('api',['python3','scripts/probe_desired_speed_api.py','--label','native-parity-20261026-api',
    '--settings',settings,'--mpc-node','cpp','--mpc-core','cpp','--guard','cpp'],cpp,300))
h=hashlib.sha256()
for p in sorted((root/'src/vehicle_execution').rglob('*.py')):h.update(p.relative_to(root/'src/vehicle_execution').as_posix().encode());h.update(p.read_bytes())
plan=dict(started_unix_s=time.time(),source_sha256=h.hexdigest(),cpp_build=json.loads((root/'cpp/build/build-manifest.json').read_text()),
    stages=[dict(stage=n,command=c,backend_environment=e,timeout_s=t) for n,c,e,t in stages],
    gates=dict(lateral_rms_m=.06,lateral_max_m=.15,round_trip_strict_s=.08,terminal_abs_error_m=.2,
        max_overshoot_m=.1,final_speed_mps=.05,window_rms_mps=.15,window_max_abs_mps=.2),
    scope='C++ core/node/guard; Python execution/API/visualization retained; no QP or planning migration',policy='one pass each, preserve failures')
(out/'basic-plan.json').write_text(json.dumps(plan,indent=2));results=[]
def cleanup_tag(tag):
    identities=set();needle=('VEHICLE_VALIDATION_ID='+tag).encode()
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            entries=(p/'environ').read_bytes().split(b'\0')
            if needle not in entries:continue
            for entry in entries:
                if entry.startswith(b'VEHICLE_LAUNCH_ID='):identities.add(entry.split(b'=',1)[1].decode())
        except OSError:pass
    for identity in identities:subprocess.run(['python3','scripts/cleanup_runtime.py','--launch-id',identity,'--exclude','0'],cwd=root,check=True)
for name,command,overrides,timeout in stages:
    print('START '+name,flush=True);env=os.environ.copy()
    for key in ('VEHICLE_CONTROLLER_CONFIG','VEHICLE_MPC_NODE','VEHICLE_MPC_CORE','VEHICLE_GUARD_BACKEND',
        'VEHICLE_STEP_SIZE','RMW_FASTRTPS_PUBLICATION_MODE','RMW_FASTRTPS_USE_QOS_FROM_XML',
        'FASTDDS_BUILTIN_TRANSPORTS','FASTDDS_DEFAULT_PROFILES_FILE','FASTRTPS_DEFAULT_PROFILES_FILE'):env.pop(key,None)
    tag='native-basic-'+name
    env.update(ROS_DOMAIN_ID='94',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',VEHICLE_MPC_TRANSPORT='inherit',
        VEHICLE_MPC_PUBLICATION='inherit',VEHICLE_VALIDATION_ID=tag);env.update(overrides)
    timed_out=False;audit=None
    with (out/(name+'-console.log')).open('w') as log:
        process=subprocess.Popen(command,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        if name=='default-1':
            audit_log=(out/'final-loading-console.log').open('w')
            audit=subprocess.Popen(['python3','scripts/audit_native_loading.py','--output',str(out/'final-native-loading.json'),'--timeout','30'],cwd=root,stdout=audit_log,stderr=subprocess.STDOUT)
        try:code=process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out=True;os.killpg(process.pid,signal.SIGTERM)
            try:code=process.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);code=process.wait()
            cleanup_tag(tag)
        if audit is not None:audit.wait(timeout=40);audit_log.close()
    results.append(dict(stage=name,exit_code=code,timed_out=timed_out));(out/'basic-results.json').write_text(json.dumps(results,indent=2));print(json.dumps(results[-1]),flush=True)
with (out/'process-audit.txt').open('w') as f:subprocess.run(['python3','scripts/check_processes.py'],cwd=root,stdout=f,check=True)
raise SystemExit(0 if all(x['exit_code']==0 and not x['timed_out'] for x in results) else 1)
