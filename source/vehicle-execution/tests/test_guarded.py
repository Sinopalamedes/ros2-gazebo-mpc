"""Opt-in mathematical gateway: real engine, concurrency and wall-clock expiry."""
from dataclasses import replace
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import patch
from tempfile import TemporaryDirectory

from vehicle_execution.execution import Execution
from vehicle_execution.execution.deployment import request_digest
from vehicle_execution.execution.guarded import GuardedFacade


MODEL=Path(__file__).resolve().parents[1]/'description/vehicle.urdf'


class GuardedTests(unittest.TestCase):
    def setUp(self):
        self.engine=Execution(targets={'A':[4.,0.]})
        self.facade=GuardedFacade(self.engine,model_path=MODEL)
        self.addCleanup(self.facade.close)
        self.episode=self.engine.episode_id
        self.profile=self.call('get_deployment_profile')

    def call(self,method,**args):
        return self.facade.call(method,dict(episode_id=self.episode,**args))

    def session(self,lease=5.,request='open'):
        return self.call('open_session',request_id=request,profile_sha256=self.profile['profile_sha256'],lease_s=lease)

    def arguments(self,session,request='move'):
        return dict(episode_id=self.episode,request_id=request,session_id=session['session_id'],epoch=session['epoch'],
                    profile_sha256=self.profile['profile_sha256'],point_id='A',points=[[i/10,0.] for i in range(41)],frame_id='world')

    def test_profile_facts_and_drift_reject_before_motion(self):
        self.assertEqual(self.profile['document']['reference']['nominal_spacing_m'],.1)
        self.assertFalse(self.profile['document']['geometry']['deployed_footprint_verified'])
        s=self.session()
        self.engine.config=replace(self.engine.config,max_speed=.9)
        args=self.arguments(s)
        with self.assertRaisesRegex(ValueError,'PROFILE_MISMATCH'):
            self.facade.call('submit_path',args)
        lookup=self.call('lookup_request',request_id='move',command_sha256=request_digest('submit_path',args))
        self.assertEqual(lookup['status'],'rejected')
        self.assertFalse(self.engine.actions)

    def test_readonly_lookup_conflict_and_duplicate_have_one_action(self):
        args=self.arguments(self.session())
        sha=request_digest('submit_path',args)
        self.assertEqual(self.call('lookup_request',request_id='move',command_sha256=sha)['status'],'not_found')
        accepted=self.facade.call('submit_path',args)
        self.assertEqual(self.facade.call('submit_path',args),accepted)
        lookup=self.call('lookup_request',request_id='move',command_sha256=sha)
        self.assertEqual(lookup['result'],accepted)
        self.assertEqual(lookup['action']['action_id'],accepted['action_id'])
        changed=dict(args,point_id='B')
        with self.assertRaisesRegex(ValueError,'REQUEST_CONFLICT'):self.facade.call('submit_path',changed)
        self.assertEqual(self.call('lookup_request',request_id='move',command_sha256='0'*64)['status'],'conflict')
        self.assertEqual(len(self.engine.actions),1)

    def test_fence_before_delayed_submission_never_starts(self):
        s=self.session();args=self.arguments(s)
        fenced=self.call('fence_session',session_id=s['session_id'],epoch=s['epoch'])
        self.assertEqual(fenced['state'],'fenced')
        self.assertNotIn('stop_verified',fenced)
        with self.assertRaisesRegex(ValueError,'SESSION_REVOKED'):self.facade.call('submit_path',args)
        self.assertFalse(self.engine.actions)
        self.assertEqual(self.call('fence_session',session_id=s['session_id'],epoch=s['epoch'])['state'],'fenced')

    def test_accepted_replay_after_fence_returns_old_action(self):
        s=self.session();args=self.arguments(s);accepted=self.facade.call('submit_path',args)
        self.call('fence_session',session_id=s['session_id'],epoch=s['epoch'])
        self.assertEqual(self.facade.call('submit_path',args),accepted)
        for _ in range(8):self.facade.tick()
        self.assertEqual(self.engine.get_action(self.episode,accepted['action_id'])['state'],'cancelled')
        self.assertEqual(len(self.engine.actions),1)

    def test_lease_expires_without_api_lock_and_brakes_after_release(self):
        s=self.session(.5);args=self.arguments(s);accepted=self.facade.call('submit_path',args)
        self.engine.state.speed_mps=.6
        # The plant cannot advance while this lock is held. The independent
        # watchdog still revokes, then the first resumed tick must brake.
        with self.facade.condition:
            time.sleep(.56)
            # Inspect without calling a helper that itself lazily expires.
            with self.facade._guard:
                self.assertEqual(self.facade._session['state'],'expired')
            status=self.call('get_session',session_id=s['session_id'])
            self.assertEqual(status['state'],'expired')
            self.assertEqual(self.facade.guard_snapshot()['session']['state'],'expired')
        row=self.facade.tick()
        self.assertLess(row['control']['acceleration_mps2'],0.)
        for _ in range(20):self.facade.tick()
        action=self.engine.get_action(self.episode,accepted['action_id'])
        self.assertEqual(action['state'],'cancelled')
        self.assertEqual(action['reason_code'],'LEASE_EXPIRED')
        self.assertLessEqual(self.engine.state.speed_mps,self.engine.config.stop_speed)
        with self.assertRaisesRegex(ValueError,'SESSION_REVOKED'):
            self.call('renew_session',session_id=s['session_id'],epoch=s['epoch'],seq=1,profile_sha256=self.profile['profile_sha256'])

    def test_expiry_during_controller_compute_cannot_apply_old_acceleration(self):
        from vehicle_execution.control import mpc
        s=self.session(.5);self.facade.call('submit_path',self.arguments(s))
        self.engine.state.speed_mps=.3
        original=mpc.advance
        first=True
        def delayed(*args,**kwargs):
            nonlocal first
            if first:
                first=False;time.sleep(.56)
            return original(*args,**kwargs)
        with patch.object(mpc,'advance',side_effect=delayed):
            row=self.facade.tick()
        self.assertLess(row['control']['acceleration_mps2'],0.)
        self.assertEqual(row['diagnostic']['motion_interlock'],'LEASE_EXPIRED')
        self.assertLess(self.engine.state.speed_mps,.3)

    def test_renewal_and_open_replay_do_not_extend_duplicate_lease(self):
        s=self.session(.5)
        self.call('renew_session',session_id=s['session_id'],epoch=s['epoch'],seq=1,profile_sha256=self.profile['profile_sha256'])
        deadline=self.facade._session['deadline']
        time.sleep(.03)
        self.session(.5)
        self.call('renew_session',session_id=s['session_id'],epoch=s['epoch'],seq=1,profile_sha256=self.profile['profile_sha256'])
        self.assertEqual(self.facade._session['deadline'],deadline)
        with self.assertRaises(ValueError):self.call('renew_session',session_id=s['session_id'],epoch=s['epoch'],seq=True,profile_sha256=self.profile['profile_sha256'])

    def test_old_episode_legacy_bypass_and_backend_are_rejected(self):
        with self.assertRaisesRegex(ValueError,'STALE_EPISODE'):
            self.facade.call('get_deployment_profile',{'episode_id':'old'})
        with self.assertRaisesRegex(ValueError,'SESSION_REQUIRED'):
            self.call('follow_path',request_id='old',point_id='A',points=[[0,0],[4,0]])
        other=Execution();other.backend='gazebo'
        with self.assertRaisesRegex(ValueError,'UNSUPPORTED_GUARDED_BACKEND'):
            GuardedFacade(other,model_path=MODEL)

    def test_close_joins_watchdog(self):
        self.session();self.facade.close()
        self.assertFalse(self.facade.guard_snapshot()['watchdog_alive'])

    def test_capacity_refuses_new_motion_without_evicting_old_lookup_or_fence(self):
        s=self.session()
        for i in range(4096-len(self.facade._records)):
            self.facade._records[f'fixture-{i}']=dict(command_sha256='0'*64,status='rejected',reason='FIXTURE')
        with self.assertRaisesRegex(ValueError,'REQUEST_CAPACITY'):
            self.facade.call('submit_path',self.arguments(s))
        self.assertFalse(self.engine.actions)
        self.assertEqual(len(self.facade._records),4096)
        self.assertEqual(self.call('fence_session',session_id=s['session_id'],epoch=s['epoch'])['state'],'fenced')

    def test_model_file_corruption_is_a_structured_rejection(self):
        with TemporaryDirectory() as directory:
            model=Path(directory)/'vehicle.urdf';model.write_bytes(MODEL.read_bytes())
            engine=Execution();facade=GuardedFacade(engine,model_path=model)
            try:
                profile=facade.call('get_deployment_profile',dict(episode_id=engine.episode_id))
                model.write_text('<invalid',encoding='utf-8')
                with self.assertRaisesRegex(ValueError,'MODEL_REVIEW_REQUIRED'):
                    facade.call('get_deployment_profile',dict(episode_id=engine.episode_id))
                with self.assertRaisesRegex(ValueError,'PROFILE_MISMATCH'):
                    facade.call('open_session',dict(episode_id=engine.episode_id,request_id='new',profile_sha256=profile['profile_sha256']))
            finally:facade.close()

    def test_new_session_and_restart_do_not_reactivate_old_authority(self):
        old=self.session()
        self.call('fence_session',session_id=old['session_id'],epoch=old['epoch'])
        new=self.session(request='new-open')
        self.assertGreater(new['epoch'],old['epoch'])
        replay=self.session()
        self.assertEqual(replay['session_id'],old['session_id'])
        self.assertEqual(replay['state'],'closed')
        self.assertEqual(self.call('get_session',session_id=new['session_id'])['state'],'active')
        self.engine.reset()
        with self.assertRaisesRegex(ValueError,'STALE_EPISODE'):
            self.facade.call('submit_path',self.arguments(new))

    def test_fence_can_pass_engine_lock_and_reject_queued_submission(self):
        s=self.session();errors=[];entered=threading.Event()
        def submit():
            entered.set()
            try:self.facade.call('submit_path',self.arguments(s))
            except ValueError as error:errors.append(str(error))
        with self.facade.condition:
            thread=threading.Thread(target=submit,daemon=True);thread.start()
            self.assertTrue(entered.wait(1))
            self.assertEqual(self.call('fence_session',session_id=s['session_id'],epoch=s['epoch'])['state'],'fenced')
        thread.join(1)
        self.assertEqual(errors,['SESSION_REVOKED'])
        self.assertFalse(self.engine.actions)

    def test_close_does_not_wait_indefinitely_for_execution_lock(self):
        held=threading.Event();release=threading.Event();closed=threading.Event()
        def holder():
            with self.facade.condition:
                held.set();release.wait(3)
        def closer():
            self.facade.close();closed.set()
        lock_thread=threading.Thread(target=holder,daemon=True)
        close_thread=threading.Thread(target=closer,daemon=True)
        lock_thread.start();self.assertTrue(held.wait(1));close_thread.start()
        try:self.assertTrue(closed.wait(.7),'close blocked on execution condition')
        finally:
            release.set();lock_thread.join(1);close_thread.join(1)


if __name__=='__main__':unittest.main()
