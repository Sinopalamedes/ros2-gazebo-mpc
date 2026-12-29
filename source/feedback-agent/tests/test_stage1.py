"""Stage 1 regression: frozen capability evidence, freshness and worker reaping."""
from copy import deepcopy
from dataclasses import asdict, replace
import json
import math
import threading
import time
import unittest

from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.decision.isolated import ProcessRecovery
from feedback_agent.decision.recovery import RuleRecovery
from feedback_agent.domain.budget import Budget
from feedback_agent.domain.tasks import parse_task
from feedback_agent.execution.profile import freeze_math_profile, verify_math_profile
from feedback_agent.execution.protocol import ExecutionError
from feedback_agent.execution.script import ScriptEnvironment
from feedback_agent.execution.process_transport import ProcessTransport
from feedback_agent.demo.backend import P1Host, p1_available
from feedback_agent.state import ObservationMonitor
from test_p1_adapter import ProviderDouble, adapter


class BlockingPolicy:
    def decide(self, context, timeout_s):
        time.sleep(60)
        return 'RETRY_REFERENCE'


class BrokenPolicy:
    def decide(self, context, timeout_s):
        raise RuntimeError('private-token-or-path')


class ProfileTests(unittest.TestCase):
    def config(self):
        return dict(dt=.1,wheelbase=1.,max_steer=.5,max_speed=1.,max_accel=1.,stop_speed=.05,
                    position_tolerance=.2,dwell=.5,observation_max_age=1.)

    def test_frozen_profile_canonical_copy_and_explicit_unknowns(self):
        config=self.config();targets={'A':(2.,0.)};sources={'provider':'a'*64}
        value=freeze_math_profile('run','episode',config,targets,sources)
        verify_math_profile(json.loads(json.dumps(value)),'run','episode',deepcopy(config),{'A':[2.,0.]},sources)
        self.assertAlmostEqual(value['geometry']['nominal_min_turning_radius_m'],1/math.tan(.5))
        self.assertIsNone(value['geometry']['footprint'])
        self.assertFalse(value['capabilities']['execution_lease'])
        config['max_speed']=999
        self.assertEqual(value['control_config']['max_speed'],1.)

    def test_changes_to_identity_config_targets_or_sources_reject(self):
        config=self.config();targets={'A':[2.,0.]};sources={'provider':'a'*64}
        value=freeze_math_profile('run','episode',config,targets,sources)
        cases=[('run','other',config,targets,sources),
               ('run','episode',dict(config,max_speed=2.),targets,sources),
               ('run','episode',config,{'A':[3.,0.]},sources),
               ('run','episode',config,targets,{'provider':'b'*64})]
        for args in cases:
            with self.subTest(args=args),self.assertRaisesRegex(ExecutionError,'PROFILE_MISMATCH'):
                verify_math_profile(value,*args)

    def test_invalid_profile_is_rejected(self):
        for value in (float('nan'),0,True):
            with self.subTest(value=value),self.assertRaisesRegex(ExecutionError,'INVALID_EXECUTION_PROFILE'):
                freeze_math_profile('run','episode',dict(self.config(),wheelbase=value),{'A':[2.,0.]},{'provider':'a'*64})


class FreshnessTests(unittest.TestCase):
    def test_repeated_adapter_observation_keeps_original_receipt(self):
        provider=ProviderDouble();env=adapter(provider)
        first=env.observe(env.episode_id)
        provider.advance_time=False
        second=env.observe(env.episode_id)
        self.assertEqual(first['received_monotonic_s'],second['received_monotonic_s'])

    def test_adapter_detects_same_sample_conflict(self):
        provider=ProviderDouble();env=adapter(provider)
        env.observe(env.episode_id)
        provider.advance_time=False;provider.speed=.1
        with self.assertRaisesRegex(ExecutionError,'OBSERVATION_CONFLICT'):
            env.observe(env.episode_id)

    def test_adapter_rejects_time_rollback(self):
        provider=ProviderDouble();env=adapter(provider)
        env.observe(env.episode_id)
        provider.sim_time=-.05
        with self.assertRaisesRegex(ExecutionError,'STALE_OBSERVATION'):
            env.observe(env.episode_id)

    def test_adapter_fatal_sample_error_cannot_silently_resume(self):
        for fault in ('conflict','rollback'):
            with self.subTest(fault=fault):
                provider=ProviderDouble();env=adapter(provider)
                env.observe(env.episode_id)
                if fault=='conflict':
                    provider.advance_time=False;provider.speed=.1
                else:
                    provider.sim_time=-.05
                with self.assertRaises(ExecutionError):env.observe(env.episode_id)
                provider.advance_time=True;provider.sim_time=10.;provider.speed=0
                with self.assertRaises(ExecutionError):env.observe(env.episode_id)

    def test_guard_blocks_new_motion_without_blocking_stop(self):
        provider=ProviderDouble()
        def reject():raise ExecutionError('PROFILE_MISMATCH')
        env=adapter(provider,motion_guard=reject)
        result=run_baseline(parse_task('前往A'),env)
        self.assertEqual(result['primary_reason'],'PROFILE_MISMATCH')
        self.assertFalse(result['command_uncertain'])
        self.assertTrue(result['stop_verified'])
        self.assertFalse(any(name=='follow_path' for name,_ in provider.calls))

    def test_closed_collector_is_unusable_immediately(self):
        sample=dict(run_id='run',episode_id='episode',contract_version='0.1',frame_id='world',
                    validity='valid',observation_id='one',sim_time_s=1.,
                    vehicle_state=dict(x_m=0.,y_m=0.,yaw_rad=0.,speed_mps=0.))
        monitor=ObservationMonitor(lambda:sample,'run','episode')
        monitor.start();self.assertTrue(monitor.wait_initial(1))
        self.assertTrue(monitor.snapshot()['usable'])
        self.assertTrue(monitor.close())
        self.assertFalse(monitor.snapshot()['usable'])
        self.assertEqual(monitor.snapshot()['error_code'],'COLLECTOR_STOPPED')


class ProcessPolicyTests(unittest.TestCase):
    def test_rule_result_and_worker_exit(self):
        policy=ProcessRecovery(RuleRecovery())
        try:
            self.assertEqual(policy.decide({'action':{'reason_code':'NO_PROGRESS'}},3),'RETRY_REFERENCE')
        finally:
            self.assertTrue(policy.close())
        self.assertFalse(policy.snapshot()['worker_alive'])

    def test_timeout_reaps_blocked_process(self):
        policy=ProcessRecovery(BlockingPolicy())
        began=time.monotonic()
        try:
            with self.assertRaisesRegex(ValueError,'POLICY_TIMEOUT'):
                policy.decide({},.5)
        finally:
            self.assertTrue(policy.close())
        self.assertLess(time.monotonic()-began,3)
        self.assertFalse(policy.snapshot()['worker_alive'])

    def test_exception_details_are_redacted(self):
        policy=ProcessRecovery(BrokenPolicy())
        try:
            with self.assertRaisesRegex(ValueError,'POLICY_WORKER_ERROR') as error:
                policy.decide({},3)
            self.assertNotIn('private',str(error.exception))
        finally:
            policy.close()

    def test_cancelled_supervision_can_reap_policy_and_does_not_retry(self):
        policy=ProcessRecovery(BlockingPolicy());cancel=threading.Event();results=[]
        env=ScriptEnvironment('recoverable')
        worker=threading.Thread(target=lambda:results.append(run_baseline(
            parse_task('前往A'),env,Budget(seconds=5),recovery_policy=policy,
            config=SupervisorConfig(io_timeout_s=3),cancelled=cancel.is_set)))
        try:
            worker.start();deadline=time.monotonic()+2
            while not policy.snapshot()['worker_alive'] and time.monotonic()<deadline:time.sleep(.01)
            self.assertTrue(policy.snapshot()['worker_alive'])
            cancel.set();worker.join(2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(results[0]['state'],'cancelled')
            self.assertTrue(results[0]['stop_verified'])
            self.assertEqual(len(env.actions),1)
        finally:
            cancel.set();policy.close();worker.join(2)
        self.assertFalse(policy.snapshot()['worker_alive'])


@unittest.skipUnless(p1_available(),'Sibling P1 mathematical source unavailable')
class OwnedProfileTests(unittest.TestCase):
    def test_actual_config_drift_blocks_submit_and_remains_stoppable(self):
        host=P1Host(speedup=10)
        try:
            profile=host.profile()['execution_profile']
            self.assertEqual(profile['control_config'],asdict(host.engine.config))
            with host.facade.condition:
                host.engine.config=replace(host.engine.config,max_speed=.8)
            with self.assertRaisesRegex(ExecutionError,'PROFILE_MISMATCH'):
                host.environment.execute('navigate_to',{'point_id':'A'},'one')
            self.assertFalse(host.engine.actions)
            self.assertTrue(host.environment.stop_vehicle('stop',host.environment.episode_id)['stop_verified'])
        finally:
            host.close()

    def test_blocked_http_read_does_not_block_cleanup_channel(self):
        host=P1Host(speedup=10)
        entered,release,cancel=threading.Event(),threading.Event(),threading.Event()
        original=host.facade.call
        results=[]
        def call(method,arguments):
            if method=='get_action' and not entered.is_set():
                entered.set();release.wait(5)
            return original(method,arguments)
        host.facade.call=call
        worker=threading.Thread(target=lambda:results.append(run_baseline(
            parse_task('前往A然后B'),host.environment,Budget(seconds=10),
            config=SupervisorConfig(io_timeout_s=3,cleanup_timeout_s=4),
            cancelled=cancel.is_set,state_snapshot=host.state_snapshot)))
        try:
            worker.start();self.assertTrue(entered.wait(2))
            cancel.set();worker.join(3)
            self.assertFalse(worker.is_alive())
            self.assertEqual(results[0]['state'],'cancelled')
            self.assertTrue(results[0]['stop_verified'])
            self.assertEqual(len(host.engine.actions),1)
        finally:
            release.set();cancel.set();worker.join(3);host.close()
        self.assertTrue(all(not item['worker_alive'] for item in host.io_snapshot()))


class TransportProcessTests(unittest.TestCase):
    def test_dead_server_returns_sanitized_error_and_worker_can_close(self):
        # An explicitly created and closed loopback socket, not a guessed service.
        import socket
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
        client=ProcessTransport(f'http://127.0.0.1:{port}',timeout_s=2)
        try:
            with self.assertRaisesRegex(ExecutionError,'P1_UNAVAILABLE'):
                client.health()
        finally:
            self.assertTrue(client.close())
        self.assertFalse(client.snapshot()['worker_alive'])

    def test_stalled_http_is_reaped_and_never_retried(self):
        from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
        entered,release=threading.Event(),threading.Event()
        requests=[]
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args):pass
            def do_GET(self):
                requests.append(1);entered.set();release.wait(5)
                try:
                    self.send_response(200);self.end_headers();self.wfile.write(b'{}')
                except OSError:pass
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        server.daemon_threads=True
        thread=threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.02})
        thread.start()
        client=ProcessTransport(f'http://127.0.0.1:{server.server_port}',timeout_s=1)
        try:
            with self.assertRaisesRegex(ExecutionError,'P1_UNAVAILABLE'):client.health()
            self.assertTrue(entered.is_set())
            self.assertFalse(client.snapshot()['worker_alive'])
            with self.assertRaisesRegex(ExecutionError,'P1_UNAVAILABLE'):client.health()
            self.assertEqual(len(requests),1)
        finally:
            client.close();release.set();server.shutdown();server.server_close();thread.join(1)
