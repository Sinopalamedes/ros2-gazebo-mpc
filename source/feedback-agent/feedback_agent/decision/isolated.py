"""One trusted policy proposal per spawned process, never an execution handle.

This is fault containment, not a sandbox for untrusted Python. Killing this
worker does not cancel any already dispatched P1 request.
"""
import json
import math
import multiprocessing
import threading
import time


def _policy_worker(connection, policy, context, timeout_s):
    try:
        proposal=policy.decide(context,timeout_s)
        payload=json.dumps(dict(ok=True,proposal=proposal),allow_nan=False).encode('utf-8')
        if len(payload)>4096:
            raise ValueError()
        connection.send_bytes(payload)
    except BaseException:
        try:
            connection.send_bytes(b'{"ok":false}')
        except (OSError,ValueError):
            pass
    finally:
        connection.close()


class ProcessRecovery:
    def __init__(self, policy):
        self.policy=policy
        self._lock=threading.Lock()
        self._process=None
        self._closed=False
        self._last_exitcode=None
        self._calls=0

    def decide(self, context, timeout_s):
        if type(timeout_s) not in (int,float) or not math.isfinite(timeout_s) or timeout_s<=0:
            raise ValueError('INVALID_POLICY_TIMEOUT')
        # JSON roundtrip limits inputs to public serializable observations.
        encoded=json.dumps(context,allow_nan=False).encode('utf-8')
        if len(encoded)>262144:
            raise ValueError('POLICY_CONTEXT_TOO_LARGE')
        context=json.loads(encoded)
        ctx=multiprocessing.get_context('spawn')
        reader,writer=ctx.Pipe(duplex=False)
        process=ctx.Process(target=_policy_worker,args=(writer,self.policy,context,timeout_s),daemon=True)
        try:
            with self._lock:
                if self._closed or self._process is not None:
                    raise ValueError('POLICY_CLOSED_OR_BUSY')
                process.start()
                self._process=process
                self._calls+=1
            writer.close()
            deadline=time.monotonic()+timeout_s
            while time.monotonic()<deadline:
                with self._lock:
                    if self._closed:
                        raise ValueError('POLICY_CLOSED')
                if reader.poll(min(.02,max(0,deadline-time.monotonic()))):
                    result=json.loads(reader.recv_bytes(4096))
                    if result.get('ok') is not True:
                        raise ValueError('POLICY_WORKER_ERROR')
                    return result['proposal']
                if not process.is_alive():
                    raise ValueError('POLICY_WORKER_EXITED')
            raise ValueError('POLICY_TIMEOUT')
        finally:
            reader.close()
            writer.close()
            with self._lock:
                if process.pid is not None:
                    self._reap(process)
                if self._process is process:
                    self._process=None

    def _reap(self, process):
        process.join(.05)
        if process.is_alive():
            process.terminate()
        process.join(.5)
        if process.is_alive():
            process.kill()
            process.join(.5)
        self._last_exitcode=process.exitcode

    def close(self):
        with self._lock:
            self._closed=True
            if self._process is not None:
                self._reap(self._process)
            return self._process is None or not self._process.is_alive()

    def snapshot(self):
        with self._lock:
            return dict(mode='spawned-policy-process',closed=self._closed,calls=self._calls,
                        worker_alive=self._process is not None and self._process.is_alive(),
                        last_exitcode=self._last_exitcode)
