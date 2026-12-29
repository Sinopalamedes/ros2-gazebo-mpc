"""Reproducible P2/P1 mathematical HTTP fault experiments, owned instances only.

Fault injection is confined to this development harness, never a model tool.
"""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import threading
import time

from .backend import P1Host
from ..decision.baseline import run_baseline, SupervisorConfig
from ..domain.budget import Budget
from ..domain.tasks import Task
from ..execution.protocol import ExecutionError
from ..planning.reference import ReferenceCatalog


CASES=('lost-response','late-after-fence','lease-expiry','locked-expiry')


def run(output,case):
    if case not in CASES:raise ValueError('INVALID_RELIABILITY_CASE')
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    def save(name,value):
        (output/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    host=None;result=None;release=threading.Event();worker=None
    try:
        route=[[i/10,0.] for i in range(41)]
        host=P1Host(targets={'A':[4.,0.]},references=ReferenceCatalog({'A':route}),protected=True,
                    lease_s=.75 if case in ('lease-expiry','locked-expiry') else 5.)
        profile=host.profile();package=Path(__file__).resolve().parents[1]
        profile['p2_source_sha256']={str(p.relative_to(package)):hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in sorted(package.rglob('*.py'))}
        save('profile.json',profile)
        client=host.session_client
        if case=='lost-response':
            original=client.transport
            class DropResponse:
                submissions=0
                def __call__(self,method,args):
                    reply=original(method,args)
                    if method=='submit_path':
                        self.submissions+=1
                        raise ExecutionError('P1_UNAVAILABLE')
                    return reply
            dropped=DropResponse();client.transport=dropped
            with (output/'trace.jsonl').open('x',encoding='utf-8') as stream:
                result=run_baseline(Task('fault-lost-response',('A',)),host.environment,
                    Budget(seconds=40,steps=3000,calls=10,recoveries=0),
                    config=SupervisorConfig(io_timeout_s=3,cleanup_timeout_s=4,poll_interval_s=.05),
                    journal=stream,state_snapshot=host.state_snapshot,recovery=False)
            result.update(injected_fault='response suppressed by harness after real HTTP accepted',
                          submitted_count=dropped.submissions,action_count=len(host.engine.actions))
            result['check_passed']=(result['state']=='completed' and result['stop_verified']
                and dropped.submissions==1 and len(host.engine.actions)==1 and client.snapshot()['reconciled'])
        elif case=='late-after-fence':
            entered=threading.Event();original=client.transport;responses=[]
            class DelaySubmission:
                def __call__(self,method,args):
                    if method=='submit_path':
                        entered.set()
                        if not release.wait(5):raise ExecutionError('P1_UNAVAILABLE')
                    return original(method,args)
            client.transport=DelaySubmission()
            arguments=dict(episode_id=client.episode_id,request_id='delayed-move',point_id='A',points=route,frame_id='world')
            def delayed():
                try:responses.append(dict(result=client('follow_path',arguments)))
                except ExecutionError as error:responses.append(dict(error=error.code))
            worker=threading.Thread(target=delayed,daemon=True);worker.start()
            if not entered.wait(3):raise ValueError('DELAY_HARNESS_NOT_ENTERED')
            client.fence();release.set();worker.join(3)
            if worker.is_alive():raise ValueError('DELAY_WORKER_NOT_STOPPED')
            intent=next(e for e in client.snapshot()['events'] if e['event']=='submit')
            lookup=client.reconcile_transport('lookup_request',dict(episode_id=client.episode_id,
                request_id='delayed-move',command_sha256=intent['command_sha256']))
            result=dict(state='rejected-after-fence',responses=responses,lookup=lookup,
                        action_count=len(host.engine.actions),check_passed=(lookup['status']=='rejected'
                        and lookup['reason']=='SESSION_REVOKED' and not host.engine.actions))
        else:
            accepted=client('follow_path',dict(episode_id=client.episode_id,request_id='lease-move',
                point_id='A',points=route,frame_id='world'))
            # Wait for actual motion, not an accepted receipt.
            deadline=time.monotonic()+3
            while host.snapshot()['observation']['vehicle_state']['speed_mps']<.15:
                if time.monotonic()>deadline:raise ValueError('MOTION_NOT_OBSERVED')
                time.sleep(.03)
            client._done.set()  # Harness simulates loss of the P2 renewal process.
            client._thread.join(2.2)
            with host.facade._guard:
                deadline_p1=host.facade._session['deadline']
            before=host.snapshot()['observation']
            if case=='locked-expiry':
                with host.facade.condition:
                    time.sleep(max(0.,deadline_p1-time.monotonic())+.08)
                    with host.facade._guard:
                        watchdog_state=deepcopy(host.facade._session)
                    # No query/lazy-expire helper was called while locked.
                    if watchdog_state['state']!='expired':raise ValueError('WATCHDOG_DID_NOT_EXPIRE')
            else:
                watchdog_state=None
            observed=[];settled=None;stop_verified=False;finished=None
            wait_until=time.monotonic()+5
            while time.monotonic()<wait_until:
                observation=client.reconcile_transport('observe',dict(episode_id=client.episode_id))
                action=client.reconcile_transport('get_action',dict(episode_id=client.episode_id,action_id=accepted['action_id']))
                observed.append(observation)
                if (observation['validity']=='valid' and observation['vehicle_state']['speed_mps']<=host.engine.config.stop_speed
                        and action['state']=='cancelled' and action['reason_code']=='LEASE_EXPIRED'):
                    settled=observation['sim_time_s'] if settled is None else settled
                    if observation['sim_time_s']-settled>=host.engine.config.dwell:
                        stop_verified=True;finished=time.monotonic();break
                else:settled=None
                time.sleep(.03)
            save('expiry-observations.json',observed)
            result=dict(state='lease-stopped' if stop_verified else 'stop-unverified',
                        observed_before_renewal_loss=before,watchdog_state_while_locked=watchdog_state,
                        action=action,stop_verified=stop_verified,stop_command_sent_before_verification=False,
                        deadline_to_verified_stop_wall_s=None if finished is None else finished-deadline_p1,
                        timing_scope='same-process development harness diagnostic; includes dwell and polling; not network latency',
                        check_passed=stop_verified)
        world=host.snapshot();save('observations.json',world['observations'])
        save('before-close.json',dict(session=client.snapshot(),guard=host.facade.guard_snapshot(),
                                      action=world['action'],observation=world['observation']))
    except Exception as error:
        result=dict(state='experiment_error',reason=type(error).__name__,detail=str(error),check_passed=False)
        raise
    finally:
        release.set()
        if worker is not None:worker.join(3)
        if host is not None:
            host.close()
            result=result or dict(state='experiment_error',check_passed=False)
            result.update(io_workers_after_close=host.io_snapshot(),collector_after_close=host.state_snapshot(),
                          session_after_close=host.session_client.snapshot(),p1_guard_after_close=host.facade.guard_snapshot(),
                          math_worker_alive_after_close=host._thread.is_alive())
        if result is not None:
            result.update(case=case,scope='owned P1 mathematical/HTTP; controlled harness faults; no ROS/Gazebo')
            save('result.json',result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=CASES,required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();result=run(args.output,args.case)
    print(json.dumps({k:result.get(k) for k in ('case','state','check_passed','deadline_to_verified_stop_wall_s')},ensure_ascii=False))
    return 0 if result['check_passed'] else 1


if __name__=='__main__':raise SystemExit(main())
