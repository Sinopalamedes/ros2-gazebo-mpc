"""Opt-in mathematical sessions. This does not protect external ROS actuators.

The watchdog never takes the engine/HTTP condition. A short separate lock
linearizes fencing and admission; the engine checks the interlock around control.
"""
import copy
from dataclasses import asdict
import math
from pathlib import Path
import threading
import time
from uuid import uuid4

from .api import Facade
from .deployment import deployment_profile, request_digest


def identifier(value):
    if not isinstance(value, str) or not 1 <= len(value) <= 128:
        raise ValueError('INVALID_ARGUMENT: identifier')
    return value


def positive_int(value):
    if type(value) is not int or value < 1:
        raise ValueError('INVALID_ARGUMENT: integer')
    return value


class GuardedFacade(Facade):
    EXTENSIONS = {'get_deployment_profile','open_session','get_session','renew_session',
                  'submit_path','lookup_request','fence_session'}

    def __init__(self, engine, *, model_path):
        super().__init__(engine)
        self.model_path = Path(model_path)
        self._profile = deployment_profile(engine, self.model_path)
        self._config = asdict(engine.config)
        self._controller = engine.controller
        self._identity = (engine.run_id, engine.episode_id)
        self._guard = threading.RLock()
        self._session = None
        self._epoch = 0
        self._records = {}
        self._done = threading.Event()
        self.engine.motion_interlock = self._interlock
        self._watchdog = threading.Thread(target=self._watch, daemon=True, name='p1-math-lease')
        self._watchdog.start()

    def _episode(self, value):
        if value != self._identity[1] or (self.engine.run_id,self.engine.episode_id) != self._identity:
            raise ValueError('STALE_EPISODE')

    def _expire(self):
        session = self._session
        if session and session['state']=='active' and time.monotonic() >= session['deadline']:
            session.update(state='expired', reason='LEASE_EXPIRED')

    def _watch(self):
        while not self._done.wait(.02):
            with self._guard:
                self._expire()

    def _view(self):
        self._expire()
        s = self._session
        return {key:copy.deepcopy(s[key]) for key in ('session_id','epoch','state','reason','lease_s')} | {
            'remaining_s':max(0., s['deadline']-time.monotonic()) if s['state']=='active' else 0.}

    def _interlock(self):
        with self._guard:
            self._expire()
            if (self._done.is_set() or (self.engine.run_id,self.engine.episode_id)!=self._identity
                    or self.engine.backend!='development_plant' or asdict(self.engine.config)!=self._config
                    or self.engine.controller is not self._controller or self.engine.controller_settings):
                if self._session:
                    self._session.update(state='fenced',reason='PROFILE_MISMATCH')
                return 'PROFILE_MISMATCH'
            if self._session is None or self._session['state']!='active':
                return self._session['reason'] if self._session else 'SESSION_REQUIRED'
            return None

    def _pin(self, sha):
        try:
            current = deployment_profile(self.engine,self.model_path)
        except (OSError, ValueError):
            raise ValueError('PROFILE_MISMATCH') from None
        if sha != self._profile['profile_sha256'] or current != self._profile:
            raise ValueError('PROFILE_MISMATCH')

    def _session_check(self, session_id, epoch=None, *, active=False):
        identifier(session_id)
        if self._session is None or session_id != self._session['session_id']:
            raise ValueError('SESSION_UNKNOWN')
        if epoch is not None and positive_int(epoch) != self._session['epoch']:
            raise ValueError('SESSION_REVOKED')
        self._expire()
        if active and self._session['state']!='active':
            raise ValueError('SESSION_REVOKED')

    def _cached(self, request_id, sha):
        identifier(request_id)
        if request_id in self._records:
            record = self._records[request_id]
            if sha != record['command_sha256']:
                raise ValueError('REQUEST_CONFLICT')
            if record['status']=='rejected':
                raise ValueError(record['reason'])
            return copy.deepcopy(record['result'])
        if len(self._records) >= 4096:
            raise ValueError('REQUEST_CAPACITY')
        return None

    def call(self, method, arguments):
        if method in {'navigate_to','follow_path','request_replan'}:
            raise ValueError('SESSION_REQUIRED')
        if method not in self.EXTENSIONS:
            return super().call(method, arguments)
        if not isinstance(arguments,dict):
            raise ValueError('INVALID_ARGUMENT')
        arguments = copy.deepcopy(arguments)
        self._episode(arguments.get('episode_id'))
        # Lease queries/renewals/fencing do not wait on the engine condition.
        if method in {'get_session','renew_session','fence_session'}:
            if method=='renew_session':
                self._pin(arguments.get('profile_sha256'))
            with self._guard:
                return getattr(self, '_'+method)(**arguments)
        with self.condition:
            if self.closing:
                raise ValueError('INTERRUPTED')
            if method=='get_deployment_profile':
                if set(arguments)!={'episode_id'}:
                    raise ValueError('INVALID_ARGUMENT')
                return deployment_profile(self.engine,self.model_path)
            with self._guard:
                if method=='lookup_request':
                    return self._lookup_request(**arguments)
                sha = request_digest(method,arguments)
                request_id = arguments.get('request_id')
                old = self._cached(request_id,sha)
                if old is not None:
                    # Opening replay must not falsely report a fresh active lease.
                    if method=='open_session':
                        return self._view() if old['session_id']==self._session['session_id'] else old | dict(
                            state='closed',reason='SESSION_SUPERSEDED',remaining_s=0.)
                    return old
            # Hashing/model file I/O must never hold the watchdog metadata lock.
            try:
                self._pin(arguments.get('profile_sha256'))
            except ValueError as error:
                with self._guard:
                    self._records[request_id] = dict(command_sha256=sha,status='rejected',reason=str(error))
                raise
            with self._guard:
                try:
                    result = getattr(self, '_'+method)(**arguments)
                except ValueError as error:
                    self._records[request_id] = dict(command_sha256=sha,status='rejected',reason=str(error))
                    raise
                self._records[request_id] = dict(command_sha256=sha,status='accepted',result=copy.deepcopy(result))
                return result

    def _open_session(self, episode_id, request_id, profile_sha256, lease_s=5.):
        if type(lease_s) not in (int,float) or not math.isfinite(lease_s) or not .5 <= lease_s <= 10:
            raise ValueError('INVALID_ARGUMENT: lease_s')
        self._expire()
        if (self._session and self._session['state']=='active') or self.engine.active:
            raise ValueError('BUSY')
        self._epoch += 1
        self._session = dict(session_id=uuid4().hex,epoch=self._epoch,state='active',reason=None,
                             lease_s=float(lease_s),deadline=time.monotonic()+lease_s,seq=0)
        return self._view()

    def _get_session(self, episode_id, session_id):
        self._session_check(session_id)
        return self._view()

    def _renew_session(self, episode_id, session_id, epoch, seq, profile_sha256):
        self._session_check(session_id,epoch,active=True)
        positive_int(seq)
        if seq < self._session['seq']:
            raise ValueError('RENEWAL_STALE')
        if seq > self._session['seq']:
            self._session.update(seq=seq,deadline=time.monotonic()+self._session['lease_s'])
        return self._view() | dict(seq=self._session['seq'])

    def _fence_session(self, episode_id, session_id, epoch):
        self._session_check(session_id,epoch)
        if self._session['state']=='active':
            self._session.update(state='fenced',reason='SESSION_FENCED')
        return self._view() | dict(stop_requested=True)

    def _submit_path(self, episode_id, request_id, session_id, epoch, profile_sha256, point_id, points, frame_id='world'):
        self._session_check(session_id,epoch,active=True)
        if asdict(self.engine.config)!=self._config or self.engine.controller is not self._controller:
            raise ValueError('PROFILE_MISMATCH')
        return self.engine.follow_path(request_id,episode_id,point_id,points,frame_id)

    def _lookup_request(self, episode_id, request_id, command_sha256):
        identifier(request_id)
        if not isinstance(command_sha256,str) or len(command_sha256)!=64 or any(c not in '0123456789abcdef' for c in command_sha256):
            raise ValueError('INVALID_ARGUMENT: digest')
        record = self._records.get(request_id)
        if record is None:
            return dict(status='not_found',request_id=request_id)
        if record['command_sha256']!=command_sha256:
            return dict(status='conflict',request_id=request_id)
        result = copy.deepcopy(record) | dict(request_id=request_id)
        action_id = result.get('result',{}).get('action_id')
        result['action'] = self.engine.get_action(episode_id,action_id) if action_id else None
        return result

    def close(self):
        with self._guard:
            if self._session:
                self._session.update(state='closed',reason='SESSION_CLOSED')
            self._done.set()
        self._watchdog.join(timeout=.2)
        # Revocation/close cannot wait indefinitely behind a stuck controller.
        # A blocked plant still has no stop proof; the interlock remains closed
        # when it resumes. Notify waiters only if the condition is obtainable.
        self.closing=True
        if self.condition.acquire(timeout=.2):
            try:self.condition.notify_all()
            finally:self.condition.release()

    def guard_snapshot(self):
        with self._guard:
            return dict(watchdog_alive=self._watchdog.is_alive(),session=self._view() if self._session else None)
