"""Fixed short batches for availability diagnosis; never retry a failure to erase it."""
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
import zipfile
from analyze_request_trace import analyze
from process_sample import sample_main_thread,find_mpc_child

root=Path(__file__).resolve().parents[1]


def source_hash():
    h=hashlib.sha256();package=root/'src/vehicle_execution'
    for f in sorted(package.rglob('*.py')):h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
    return h.hexdigest()


def resource_sample():
    result=dict(monotonic_s=time.monotonic())
    try:
        values=[int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:]]
        result.update(cpu_ticks_total=sum(values[:8]),cpu_ticks_idle=sum(values[3:5]))
        result['loadavg']=Path('/proc/loadavg').read_text().strip()
        match=re.search(r'MemAvailable:\s+(\d+)',Path('/proc/meminfo').read_text());result['mem_available_kib']=int(match[1]) if match else None
        for kind in ('cpu','io','memory'):
            path=Path('/proc/pressure')/kind
            result[kind+'_pressure']=path.read_text().strip() if path.exists() else None
        path=Path('/sys/fs/cgroup/cpu.stat');result['cgroup_cpu_stat']=path.read_text().strip() if path.exists() else None
    except OSError as error:result['error']=type(error).__name__
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--batch',type=int,required=True)
    p.add_argument('--label',default='request-trace-soak-20261026')
    p.add_argument('--publication',choices=['inherit','synchronous','asynchronous'],default='inherit')
    p.add_argument('--transport',choices=['inherit','UDPv4'],default='inherit')
    p.add_argument('--batches',type=int,default=15)
    a=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]+',a.label):p.error('label must be a directory name')
    if not 1<=a.batch<=a.batches<=15:p.error('Require 1 <= batch <= batches <= 15')
    base=root/'reports'/a.label;base.mkdir(exist_ok=True)
    plan=dict(batches=a.batches,cases_per_batch=4,profiles=['four','five'],targets=['B','C'],source_sha256=source_hash(),
              budget_s=.08,publication=a.publication,transport=a.transport,main_thread_sampling=True,policy='All failures retained; no run-until-pass retries',environment_notes='Normal desktop/agent host, not a dedicated real-time host; live instance audit is recorded separately')
    plan['settings_sha256']=hashlib.sha256((root/'configs/qp-actuator.json').read_bytes()).hexdigest()
    plan['transport_profile_sha256']=hashlib.sha256((root/'configs/mpc-loopback-udp.xml').read_bytes()).hexdigest()
    diagnostic_scripts=['request_trace_soak.py','process_sample.py','analyze_request_trace.py','run_gazebo.sh']
    plan['diagnostic_scripts_sha256']={name:hashlib.sha256((root/'scripts'/name).read_bytes()).hexdigest() for name in diagnostic_scripts}
    if (base/'plan.json').exists():
        previous=json.loads((base/'plan.json').read_text())
        if previous['source_sha256']!=plan['source_sha256']:raise SystemExit('SOAK_SOURCE_CHANGED: start a separately labeled plan')
        if previous.get('publication','inherit')!=a.publication:raise SystemExit('SOAK_PUBLICATION_CHANGED')
        if previous.get('transport','inherit')!=a.transport:raise SystemExit('SOAK_TRANSPORT_CHANGED')
        if previous['batches']!=a.batches:raise SystemExit('SOAK_BATCH_COUNT_CHANGED')
        if previous.get('status','').startswith('ended'):raise SystemExit('SOAK_PLAN_CLOSED')
        if previous.get('settings_sha256')!=plan['settings_sha256'] or previous.get('diagnostic_scripts_sha256')!=plan['diagnostic_scripts_sha256']:
            raise SystemExit('SOAK_SETTINGS_OR_DIAGNOSTICS_CHANGED')
        if previous.get('transport_profile_sha256')!=plan['transport_profile_sha256']:raise SystemExit('SOAK_TRANSPORT_PROFILE_CHANGED')
    else:
        (base/'plan.json').write_text(json.dumps(plan,indent=2))
        with zipfile.ZipFile(base/'frozen-source.zip','x',zipfile.ZIP_DEFLATED) as archive:
            for file in (root/'src/vehicle_execution').rglob('*.py'):archive.write(file,file.relative_to(root))
            for name in diagnostic_scripts:archive.write(root/'scripts'/name,'scripts/'+name)
            archive.write(root/'configs/qp-actuator.json','configs/qp-actuator.json')
            archive.write(root/'configs/mpc-loopback-udp.xml','configs/mpc-loopback-udp.xml')
    out=base/f'batch-{a.batch:02}';out.mkdir(exist_ok=False)
    settings=out/'actuator-settings.json';settings.write_bytes((root/'configs/qp-actuator.json').read_bytes())
    samples=deque(maxlen=20000);stopped=threading.Event();dropped=[0];process=None
    def sample():
        active_parent=None;mpc_pid=None
        while not stopped.is_set():
            if len(samples)==samples.maxlen:dropped[0]+=1
            row=resource_sample();parent=process.pid if process is not None and process.poll() is None else None
            if parent!=active_parent:active_parent=parent;mpc_pid=None
            if parent is not None:
                if mpc_pid is None:mpc_pid=find_mpc_child(parent)
                if mpc_pid is not None:row['mpc_main_thread']=sample_main_thread(mpc_pid)
            samples.append(row);stopped.wait(.02)
    thread=threading.Thread(target=sample,daemon=True);thread.start();results=[];process=None
    try:
        for profile in plan['profiles']:
            for target in plan['targets']:
                name=f'{profile}-{target}'
                env=os.environ.copy()
                for key in ('VEHICLE_MPC_NODE','VEHICLE_MPC_CORE','VEHICLE_GUARD_BACKEND','VEHICLE_CONTROLLER_CONFIG','VEHICLE_CONTROLLER','VEHICLE_RUNTIME_DIR'):env.pop(key,None)
                command=['bash',str(root/'scripts/run_gazebo.sh'),'--controller','qp','--mpc-publication',a.publication,'--mpc-transport',a.transport,'--target',target]
                if profile=='five':command+=['--controller-config',str(settings)]
                started=time.monotonic();print('START '+name,flush=True)
                process=subprocess.Popen(command,cwd=root,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
                try:output,_=process.communicate(timeout=210)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try:output,_=process.communicate(timeout=12)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);output,_=process.communicate()
                (out/(name+'.log')).write_text(output)
                runs=[s.split('=',1)[1] for s in output.splitlines() if s.startswith('RUN_DIR=')]
                result=dict(profile=profile,target=target,exit_code=process.returncode,started_monotonic_s=started,ended_monotonic_s=time.monotonic(),run_dir=runs[-1] if runs else None)
                if runs:
                    run=root/runs[-1];report=json.loads((run/'report.json').read_text());manifest=json.loads((run/'manifest.json').read_text())
                    records=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
                    result.update(status=report['status'],stop_verified=report['stop_verified'],max_round_trip_s=report['max_control_round_trip_s'],
                        source_unchanged=manifest['source_sha256']==plan['source_sha256'])
                    runtime=Path(manifest['runtime_dir'])
                    launch_settings=json.loads((runtime/'mpc-launch-settings.json').read_text())
                    result['transport_configuration_valid']=launch_settings['requested_transport']==a.transport
                    if a.transport=='UDPv4':
                        checked=json.loads((runtime/'mpc-transport-validation.json').read_text())
                        result['transport_configuration_valid'] &= (checked['validation']['passed'] and
                            checked['profile_sha256']==plan['transport_profile_sha256'] and
                            hashlib.sha256((runtime/'mpc-transport.xml').read_bytes()).hexdigest()==plan['transport_profile_sha256'] and
                            hashlib.sha256((runtime/'dds-profile-probe').read_bytes()).hexdigest()==checked['probe_sha256'])
                    try:
                        timeline=analyze(records,manifest['runtime_dir']);(out/(name+'-timeline.json')).write_text(json.dumps(timeline,indent=2))
                        result.update(trace_requests=timeline['requests'],trace_missing=timeline['missing_server_records'],trace_dropped=timeline['dropped'],
                            failures=[r for r in timeline['results'] if r['error']])
                    except (OSError,ValueError) as error:result['trace_error']=str(error)
                results.append(result)
                (out/'results.json').write_text(json.dumps(results,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='failures'}),flush=True)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        stopped.set();thread.join(timeout=2)
        (out/'resources.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in samples))
        (out/'resource-summary.json').write_text(json.dumps(dict(samples=len(samples),dropped=dropped[0])))
    summary=dict(completed=len(results)==4,all_tasks_succeeded=all(r['exit_code']==0 for r in results),
        transport_configuration_valid=all(r.get('transport_configuration_valid',False) for r in results),
        all_stop_verified=all(r.get('stop_verified',False) for r in results),source_unchanged=source_hash()==plan['source_sha256'],
        trace_complete=all(r.get('trace_missing')==0 and r.get('trace_dropped')==0 for r in results),results=results)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    complete=sorted(base.glob('batch-*/summary.json'))
    (base/'progress.json').write_text(json.dumps(dict(planned_batches=a.batches,completed_batches=[p.parent.name for p in complete],
         tasks=sum(len(json.loads(p.read_text())['results']) for p in complete)),indent=2))
    # A protected failure is retained as data; success of collection isn't task success.
    print(json.dumps({k:v for k,v in summary.items() if k!='results'}))


if __name__=='__main__':main()
