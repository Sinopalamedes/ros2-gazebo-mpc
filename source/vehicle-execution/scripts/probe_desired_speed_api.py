"""Real Gazebo HTTP optional-speed contract, including rejects and idempotency."""
import json
import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
from urllib.error import HTTPError,URLError
from urllib.request import Request,urlopen

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser()
parser.add_argument('--label',default='desired-speed-20261026-api')
parser.add_argument('--settings',default='configs/baseline-curve.json')
parser.add_argument('--mpc-node',choices=['python','cpp'],default='python')
parser.add_argument('--mpc-core',choices=['python','cpp'],default='python')
parser.add_argument('--guard',choices=['python','cpp'],default='python')
options=parser.parse_args()
if Path(options.label).name!=options.label:parser.error('label must be a directory name')
out=root/'reports'/options.label;out.mkdir(exist_ok=False)
with socket.socket() as probe:
    probe.bind(('127.0.0.1',18767))
address='http://127.0.0.1:18767';checks=[];result=dict(passed=False)


def call(method,arguments,error=None):
    body=json.dumps(dict(method=method,arguments=arguments),allow_nan=False).encode()
    try:
        with urlopen(Request(address+'/tool',data=body,headers={'Content-Type':'application/json'}),timeout=3) as response:
            response_data=json.load(response)['result']
        if error:raise AssertionError('expected rejection '+error)
    except HTTPError as failure:
        response_data=json.load(failure)
        if error is None or error not in response_data.get('error',''):raise
    checks.append(dict(method=method,arguments=arguments,response=response_data,expected_error=error))
    return response_data


log=(out/'runner.log').open('w')
process=subprocess.Popen(['bash','scripts/run_gazebo.sh','--controller','baseline','--controller-config',options.settings,
    '--mpc-node',options.mpc_node,'--mpc-core',options.mpc_core,'--guard',options.guard,'--serve','--port','18767'],cwd=root,
    env=dict(os.environ,ROS_DOMAIN_ID='84'),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
    deadline=time.monotonic()+30
    while True:
        if process.poll() is not None:raise RuntimeError('server exited during startup')
        try:
            with urlopen(address+'/health',timeout=.5) as response:health=json.load(response)
            episode=health['episode_id']
            if call('observe',dict(episode_id=episode))['validity']=='valid':break
        except (URLError,TimeoutError):pass
        if time.monotonic()>deadline:raise TimeoutError('server readiness')
        time.sleep(.1)
    payload=dict(request_id='speed-http',episode_id=episode,point_id='HTTP',points=[[0,0],[5,0]],desired_speed_mps=.5)
    for value in (0,-.1,True):
        call('follow_path',dict(payload,request_id='bad-'+str(value),desired_speed_mps=value),'INVALID_ARGUMENT')
    accepted=call('follow_path',payload)
    if call('follow_path',payload)!=accepted:raise AssertionError('idempotency')
    call('follow_path',dict(payload,desired_speed_mps=.6),'REQUEST_CONFLICT')
    deadline=time.monotonic()+60
    while True:
        status=call('get_action',dict(episode_id=episode,action_id=accepted['action_id']))
        if status['state'] in ('succeeded','failed','cancelled','timed_out'):break
        if time.monotonic()>deadline:raise TimeoutError('HTTP action')
        time.sleep(.1)
    observation=call('observe',dict(episode_id=episode))
    result.update(health=health,status=status,passed=status['state']=='succeeded'
        and observation['validity']=='valid' and observation['vehicle_state']['speed_mps']<=.05)
except Exception as error:
    result['error']=repr(error)
finally:
    interrupted=False;forced=False
    if process.poll() is None:
        interrupted=True
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            forced=True
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
    log.close()
    result.update(runner_exit_code=process.returncode,controlled_sigint=interrupted,forced_shutdown=forced)
    directories=[line.split('=',1)[1] for line in (out/'runner.log').read_text().splitlines() if line.startswith('RUN_DIR=')]
    if directories:
        run=root/directories[-1];manifest=json.loads((run/'manifest.json').read_text())
        rows=[json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
        computed=[r for r in rows if r['diagnostic'].get('solver_status')=='finite_candidates_optimal']
        result.update(run_dir=directories[-1],source_sha256=manifest['source_sha256'],
            metadata=manifest['reference_desired_speeds_mps'],computed_samples=len(computed),controller_settings=manifest['controller_settings'])
        result['passed'] &= manifest['controller_settings']==json.loads((root/options.settings).read_text())
        result['passed'] &= all(manifest[key]['backend']==backend for key,backend in (
            ('mpc_node_implementation',options.mpc_node),('mpc_core_implementation',options.mpc_core),
            ('actuator_implementation',options.guard)))
        saved=json.loads((run/'report.json').read_text())
        # run_gazebo.sh explicitly exits 130 for the probe-requested SIGINT.
        # Forced TERM/KILL or unknown exits remain failures even if motion ended.
        exit_ok=process.returncode==0 or (process.returncode==130 and interrupted and not forced)
        result['passed'] &= exit_ok and bool(computed) and manifest['reference_desired_speeds_mps']==[.5]
        result['passed'] &= saved['status']['state']=='succeeded' and saved['stop_verified']
        result['passed'] &= all(r['diagnostic']['desired_speed_mps']==.5 for r in computed)
        result['passed'] &= not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids']
    else:result['passed']=False
    result['checks']=checks
    (out/'report.json').write_text(json.dumps(result,indent=2))
print(json.dumps({key:value for key,value in result.items() if key!='checks'}))
raise SystemExit(0 if result['passed'] else 1)
