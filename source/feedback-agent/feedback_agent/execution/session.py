"""P2 consumer of the explicit, opt-in P1 mathematical session extension.

No motion retry. Lost replies use a separate read-only reconciliation channel;
renewals have their own process/connection and never run in model execution.
"""
from collections import deque
from copy import deepcopy
import hashlib
import json
import threading
from uuid import uuid4

from .protocol import ExecutionError


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',', ':'),
                                    ensure_ascii=True,allow_nan=False).encode('utf-8')).hexdigest()


class SessionClient:
    def __init__(self, transport, reconcile_transport, renewal_transport, cleanup_transport, *, lease_s=5.):
        self.transport=transport
        self.reconcile_transport=reconcile_transport
        self.renewal_transport=renewal_transport
        self.cleanup_transport=cleanup_transport
        self._done=threading.Event()
        self._lock=threading.RLock()
        self._events=deque(maxlen=128)
        self._fault=None
        self._fenced=False
        self._reconciled=False
        self._thread=None
        self.identity=transport.health()
        self.episode_id=self.identity['episode_id']
        self.profile=transport('get_deployment_profile',dict(episode_id=self.episode_id))
        self._validate_profile()
        self.sha=self.profile['profile_sha256']
        self.session=transport('open_session',dict(episode_id=self.episode_id,request_id=uuid4().hex,
                                                 profile_sha256=self.sha,lease_s=lease_s))
        self._validate_session(self.session)
        self._thread=threading.Thread(target=self._heartbeat,daemon=True,name='p2-session-renewal')
        self._thread.start()

    def _validate_profile(self):
        try:
            p=self.profile;d=p['document']
            if (p['extension_version']!='p1-guarded-math-0.1' or p['profile_sha256']!=digest(d)
                    or any(p[k]!=self.identity[k] or d[k]!=self.identity[k] for k in ('run_id','episode_id'))
                    or d['contract_version']!='0.1' or self.identity['contract_version']!='0.1'
                    or d['frame']!=dict(name='world',reference_point='rear_axle',position_unit='m',yaw_unit='rad',speed_unit='m/s')
                    or d['reference']['mode']!='legacy_index' or d['reference']['nominal_spacing_m']!=.1
                    or d['capabilities']['scope']!='owned-mathematical-only'
                    or not all(d['capabilities'][k] is True for k in ('request_lookup','cancellation_fence','execution_lease'))):
                raise ValueError()
        except (ValueError,TypeError,KeyError):
            raise ExecutionError('PROFILE_MISMATCH') from None

    def _validate_session(self, value):
        try:
            if (not isinstance(value['session_id'],str) or not value['session_id']
                    or type(value['epoch']) is not int or value['epoch']<1 or value['state']!='active'
                    or type(value['lease_s']) not in (int,float) or not .5<=value['lease_s']<=10
                    or value['remaining_s']<=0):
                raise ValueError()
        except (ValueError,TypeError,KeyError):
            raise ExecutionError('SESSION_UNAVAILABLE') from None

    def health(self):
        return dict(self.identity)

    def _arguments(self):
        return dict(episode_id=self.episode_id,session_id=self.session['session_id'],epoch=self.session['epoch'])

    def _heartbeat(self):
        seq=0
        while not self._done.wait(self.session['lease_s']/3):
            seq+=1
            try:
                reply=self.renewal_transport('renew_session',dict(self._arguments(),seq=seq,profile_sha256=self.sha))
                self._validate_session(reply)
                if reply['session_id']!=self.session['session_id'] or reply['epoch']!=self.session['epoch'] or reply.get('seq')!=seq:
                    raise ExecutionError('SESSION_UNAVAILABLE')
                with self._lock:self._events.append(dict(event='renewed',seq=seq))
            except Exception:
                if self._done.is_set():
                    return
                with self._lock:
                    self._fault='SESSION_RENEWAL_FAILED'
                    self._events.append(dict(event='renewal_failed',seq=seq))
                self._done.set()
                try:self.fence()
                except Exception:pass
                return

    def fence(self):
        # Independent cleanup channel. Receipt proves revocation, not stopping.
        self._done.set()
        with self._lock:
            if self._fenced:return
        reply=self.cleanup_transport('fence_session',self._arguments())
        if (reply.get('session_id')!=self.session['session_id'] or reply.get('epoch')!=self.session['epoch']
                or reply.get('state') not in ('fenced','expired','closed') or reply.get('stop_requested') is not True):
            raise ExecutionError('FENCE_UNVERIFIED')
        with self._lock:
            self._fenced=True
            self._events.append(dict(event='fenced',state=reply['state']))

    def __call__(self, method, arguments):
        if method=='stop_vehicle':
            self.fence()
            return self.cleanup_transport(method,arguments)
        if method in ('navigate_to','request_replan'):
            raise ExecutionError('SESSION_METHOD_UNSUPPORTED')
        if method!='follow_path':
            client=self.reconcile_transport if self._reconciled else self.transport
            return client(method,arguments)
        with self._lock:
            if self._fault or self._fenced or self._done.is_set() or self._reconciled:
                raise ExecutionError('SESSION_UNAVAILABLE')
        if arguments.get('episode_id')!=self.episode_id or set(arguments)-{'episode_id','request_id','point_id','points','frame_id'}:
            raise ExecutionError('SESSION_METHOD_UNSUPPORTED')
        command=deepcopy(arguments) | self._arguments() | dict(profile_sha256=self.sha)
        sha=digest(['submit_path',command])
        with self._lock:self._events.append(dict(event='submit',request_id=command['request_id'],command_sha256=sha))
        try:
            return self.transport('submit_path',command)
        except ExecutionError as error:
            if error.code not in ('P1_UNAVAILABLE','P1_CALL_FAILED','INVALID_RESPONSE','P1_REQUEST_REJECTED'):
                raise
            # Exactly one read-only query, never re-send submit_path or change ID.
            reply=self.reconcile_transport('lookup_request',dict(episode_id=self.episode_id,
                request_id=command['request_id'],command_sha256=sha))
            if (reply.get('status')=='rejected' and reply.get('command_sha256')==sha
                    and reply.get('request_id')==command['request_id']):
                reason=reply.get('reason','').split(':',1)[0]
                if reason in {'PROFILE_MISMATCH','BUSY','STALE_OBSERVATION','INVALID_ARGUMENT',
                              'SESSION_REVOKED','SESSION_UNKNOWN','REQUEST_CAPACITY'}:
                    with self._lock:self._events.append(dict(event='request_rejected',request_id=command['request_id'],reason=reason))
                    raise ExecutionError(reason) from None
            if (reply.get('status')!='accepted' or reply.get('command_sha256')!=sha
                    or reply.get('request_id')!=command['request_id'] or not isinstance(reply.get('result'),dict)
                    or not isinstance(reply['result'].get('action_id'),str)):
                raise ExecutionError('COMMAND_UNCERTAIN') from None
            with self._lock:
                self._reconciled=True
                self._events.append(dict(event='reconciled',request_id=command['request_id'],action_id=reply['result']['action_id']))
            return reply['result']

    def cleanup_call(self, method, arguments):
        if method=='stop_vehicle':
            self.fence()
        return self.cleanup_transport(method,arguments)

    def snapshot(self):
        with self._lock:
            return dict(extension_version='p1-guarded-math-0.1',profile_sha256=self.sha,
                        session_id=self.session['session_id'],epoch=self.session['epoch'],fault=self._fault,
                        fence_confirmed=self._fenced,reconciled=self._reconciled,
                        renewal_worker_alive=self._thread is not None and self._thread.is_alive(),events=list(self._events))

    def close(self):
        try:self.fence()
        finally:
            self._done.set()
            # Deadline/termination of this independent client breaks a stalled renewal.
            self.renewal_transport.close()
            if self._thread is not None:self._thread.join(timeout=2.2)
