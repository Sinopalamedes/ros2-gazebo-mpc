"""Bounded launch/isolation tests; never signals processes by executable name."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import Request, urlopen

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--label', default='control-lifecycle-20261025')
args = parser.parse_args()
directory = root/'reports'/args.label
directory.mkdir(parents=True, exist_ok=False)
launched = []
results = {}

def launch(name, domain, arguments):
    log_path = directory/(name+'.log')
    log = log_path.open('w')
    process = subprocess.Popen(['bash', str(root/'scripts/run_gazebo.sh'), *arguments],
                               cwd=root, env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    value = dict(name=name, process=process, log=log, path=log_path)
    launched.append(value)
    return value

def runtime(value, timeout=15):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        lines = value['path'].read_text().splitlines()
        for line in lines:
            if line.endswith('/world.sdf'):
                return Path(line).parent
        if value['process'].poll() is not None:
            break
        time.sleep(0.05)
    raise RuntimeError('No runtime for '+value['name'])

def finished(value, timeout=60):
    code = value['process'].wait(timeout=timeout)
    value['log'].close()
    run = runtime(value)
    cleanup = json.loads((run/'cleanup.json').read_text())
    result = dict(exit_code=code, runtime_dir=str(run), cleanup=cleanup)
    assert cleanup['remaining_pids']==[]
    lines = value['path'].read_text().splitlines()
    records = [line.split('RUN_DIR=',1)[1] for line in lines if line.startswith('RUN_DIR=')]
    if records:
        result['run_dir']=records[-1]
        result['manifest']=json.loads((root/records[-1]/'manifest.json').read_text())
        result['report']=json.loads((root/records[-1]/'report.json').read_text())
    return result

def health(port):
    deadline = time.monotonic()+20
    while time.monotonic() < deadline:
        try:
            with urlopen(f'http://127.0.0.1:{port}/health', timeout=0.5) as response:
                return json.load(response)
        except OSError:
            time.sleep(0.05)
    raise RuntimeError('Health timeout')

try:
    one=launch('parallel-default',77,['--target','A'])
    runtime(one)
    duplicate=launch('same-domain',77,['--target','A'])
    assert duplicate['process'].wait(timeout=5)==2
    duplicate['log'].close()
    results['same_domain_rejected']=True
    two=launch('parallel-override',78,['--xacro','wheelbase:=1.2','--xacro','max_speed:=0.8','--target','B'])
    results['parallel_default']=finished(one)
    results['parallel_override']=finished(two)
    for key in ('parallel_default','parallel_override'):
        assert results[key]['exit_code']==0 and results[key]['report']['stop_verified']
    a,b=results['parallel_default'],results['parallel_override']
    assert a['runtime_dir']!=b['runtime_dir']
    assert a['manifest']['config']['wheelbase']==1 and b['manifest']['config']['wheelbase']==1.2
    assert a['manifest']['robot_description_sha256']!=b['manifest']['robot_description_sha256']
    failure=launch('startup-failure',79,['--not-a-valid-node-argument'])
    results['startup_failure']=finished(failure,timeout=20)
    assert results['startup_failure']['exit_code']!=0
    interrupted=launch('signal-exit',80,['--serve','--port','18767'])
    health(18767)
    start=time.monotonic()
    os.killpg(interrupted['process'].pid,signal.SIGTERM)
    results['signal_exit']=finished(interrupted,timeout=10)
    results['signal_exit']['wall_to_exit_s']=time.monotonic()-start
    assert results['signal_exit']['exit_code']==143
    guard=launch('guard-exit',81,['--serve','--port','18768'])
    health(18768)
    owned=runtime(guard)
    from cleanup_runtime import owned_processes
    candidates=[]
    for pid in owned_processes(owned.name,{os.getpid(),os.getppid()}):
        try:
            cmdline=Path(f'/proc/{pid}/cmdline').read_bytes()
            if b'vehicle_execution.ros.actuator_guard' in cmdline or b'vehicle-actuator-guard' in cmdline:
                candidates.append(pid)
        except OSError:
            pass
    assert len(candidates)==1
    os.kill(candidates[0],signal.SIGKILL)
    results['guard_exit']=finished(guard,timeout=10)
    assert results['guard_exit']['exit_code']!=0
    results['passed']=True
finally:
    for value in launched:
        if value['process'].poll() is None:
            os.killpg(value['process'].pid,signal.SIGTERM)
            try:
                value['process'].wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(value['process'].pid,signal.SIGKILL)
                value['process'].wait(timeout=2)
        if not value['log'].closed:
            value['log'].close()
    (directory/'report.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
print(json.dumps({key: value if isinstance(value,bool) else value.get('exit_code') for key,value in results.items()}))
