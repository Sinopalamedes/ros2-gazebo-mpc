"""Consumer tests against the real P1 math/HTTP gateway, not canned replies."""
from copy import deepcopy
from pathlib import Path
import sys
import threading
import time
import unittest

from feedback_agent.demo.backend import P1_SOURCE
from feedback_agent.execution.transport import HttpTransport
from feedback_agent.execution.protocol import ExecutionError
from feedback_agent.execution.session import SessionClient
from feedback_agent.execution.profile import freeze_math_profile
from feedback_agent.execution.p1 import P1Adapter
from feedback_agent.planning.reference import ReferenceCatalog
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.domain.budget import Budget
from feedback_agent.domain.tasks import Task

if str(P1_SOURCE) not in sys.path:sys.path.insert(0,str(P1_SOURCE))
from vehicle_execution.execution import Execution
from vehicle_execution.execution.api import start_server
from vehicle_execution.execution.guarded import GuardedFacade


class Direct:
    def __init__(self,url):self.client=HttpTransport(url,1.);self.submits=0
    def health(self):return self.client.health()
    def __call__(self,method,args):
        if method=='submit_path':self.submits+=1
        return self.client(method,args)
    def close(self):pass


class DropReply(Direct):
    def __init__(self,url,*,before=False):super().__init__(url);self.before=before
    def __call__(self,method,args):
        if method!='submit_path':return super().__call__(method,args)
        if self.before:
            self.submits+=1
        else:
            super().__call__(method,args)
        raise ExecutionError('P1_UNAVAILABLE')


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.engine=Execution(targets={'A':[2.,0.]})
        self.facade=GuardedFacade(self.engine,model_path=P1_SOURCE.parent/'description/vehicle.urdf')
        self.server=start_server(self.facade,0)
        self.url=f'http://127.0.0.1:{self.server.server_port}'
        self.done=threading.Event()
        def tick():
            while not self.done.wait(.01):self.facade.tick()
        self.ticker=threading.Thread(target=tick,daemon=True);self.ticker.start()
        self.clients=[]

    def tearDown(self):
        for client in self.clients:
            try:client.close()
            except Exception:pass
        self.done.set();self.ticker.join(2)
        self.facade.close();self.server.shutdown();self.server.server_close()

    def client(self,transport=None,lease=5.):
        client=SessionClient(transport or Direct(self.url),Direct(self.url),Direct(self.url),Direct(self.url),lease_s=lease)
        self.clients.append(client)
        return client

    def args(self,client,request='move'):
        return dict(episode_id=client.episode_id,request_id=request,point_id='A',frame_id='world',
                    points=[[i/10,0.] for i in range(21)])

    def test_lost_accepted_response_reconciles_unique_action_and_finishes(self):
        transport=DropReply(self.url);client=self.client(transport)
        environment=P1Adapter(client,ReferenceCatalog({'A':[[i/10,0.] for i in range(21)]}),
                              cleanup_transport=client.cleanup_call,poll_interval_s=.01)
        result=run_baseline(Task('lost-reply',('A',)),environment,Budget(seconds=20,steps=2000),
                            config=SupervisorConfig(io_timeout_s=2,cleanup_timeout_s=3,poll_interval_s=.01),recovery=False)
        self.assertEqual(result['state'],'completed',result)
        self.assertTrue(result['stop_verified'])
        self.assertTrue(client.snapshot()['reconciled'])
        self.assertTrue(client.snapshot()['fence_confirmed'])
        self.assertEqual(transport.submits,1)
        self.assertEqual(len(self.engine.actions),1)

    def test_not_found_does_not_trigger_motion_retry(self):
        transport=DropReply(self.url,before=True);client=self.client(transport)
        with self.assertRaisesRegex(ExecutionError,'COMMAND_UNCERTAIN'):
            client('follow_path',self.args(client))
        self.assertEqual(transport.submits,1)
        self.assertFalse(self.engine.actions)
        client.fence()
        self.assertTrue(client.snapshot()['fence_confirmed'])

    def test_supervisor_keeps_unknown_submit_uncertain_after_stop(self):
        transport=DropReply(self.url,before=True);client=self.client(transport)
        environment=P1Adapter(client,ReferenceCatalog({'A':[[i/10,0.] for i in range(21)]}),
                              cleanup_transport=client.cleanup_call,poll_interval_s=.01)
        result=run_baseline(Task('unknown-reply',('A',)),environment,Budget(seconds=10,steps=100),
                            config=SupervisorConfig(io_timeout_s=2,cleanup_timeout_s=3,poll_interval_s=.01),recovery=False)
        self.assertEqual(result['state'],'command_uncertain',result)
        self.assertEqual(result['primary_reason'],'COMMAND_UNCERTAIN')
        self.assertFalse(result['stop_verified'])
        self.assertTrue(result['observed_stop_verified'] if 'observed_stop_verified' in result else result['trace'][-1]['observed_stop_verified'])
        self.assertEqual(transport.submits,1)

    def test_fence_rejects_late_motion_and_stops_renewal(self):
        client=self.client();client.fence()
        with self.assertRaisesRegex(ExecutionError,'SESSION_UNAVAILABLE'):
            client('follow_path',self.args(client))
        self.assertFalse(self.engine.actions)

    def test_renewal_independent_of_blocked_motion_client(self):
        entered=threading.Event();release=threading.Event()
        class Block(Direct):
            def __call__(self,method,args):
                if method=='submit_path':entered.set();release.wait(2)
                return super().__call__(method,args)
        client=self.client(Block(self.url),lease=.5)
        results=[]
        thread=threading.Thread(target=lambda:results.append(client('follow_path',self.args(client))),daemon=True)
        thread.start()
        try:
            self.assertTrue(entered.wait(1))
            time.sleep(.7)
            status=Direct(self.url)('get_session',dict(episode_id=client.episode_id,session_id=client.session['session_id']))
            self.assertEqual(status['state'],'active')
            self.assertGreaterEqual(len([e for e in client.snapshot()['events'] if e['event']=='renewed']),2)
        finally:
            release.set();thread.join(2)
        self.assertEqual(len(results),1)

    def test_profile_tampering_is_rejected_before_open(self):
        class Tamper(Direct):
            def __call__(self,method,args):
                value=super().__call__(method,args)
                if method=='get_deployment_profile':
                    value=deepcopy(value);value['document']['reference']['nominal_spacing_m']=.05
                return value
        with self.assertRaisesRegex(ExecutionError,'PROFILE_MISMATCH'):
            self.client(Tamper(self.url))
        self.assertIsNone(self.facade.guard_snapshot()['session'])

    def test_exported_profile_matches_enabled_extension_capabilities(self):
        from dataclasses import asdict
        client=self.client();document=client.profile['document']
        frozen=freeze_math_profile(self.engine.run_id,self.engine.episode_id,asdict(self.engine.config),
                                  self.engine.targets,document['source_hashes'],protected_profile=client.profile)
        self.assertTrue(frozen['capabilities']['request_lookup'])
        self.assertTrue(frozen['capabilities']['cancellation_fence'])
        self.assertFalse(frozen['capabilities']['original_reference_retry'])
        self.assertFalse(frozen['capabilities']['ros_execution_lease'])

    def test_provider_rejection_is_reconciled_without_leaking_raw_http_error(self):
        from dataclasses import replace
        client=self.client();self.engine.config=replace(self.engine.config,max_speed=.9)
        with self.assertRaisesRegex(ExecutionError,'PROFILE_MISMATCH'):
            client('follow_path',self.args(client))
        self.assertFalse(self.engine.actions)
        self.assertEqual(client.snapshot()['events'][-1]['event'],'request_rejected')


if __name__=='__main__':unittest.main()
