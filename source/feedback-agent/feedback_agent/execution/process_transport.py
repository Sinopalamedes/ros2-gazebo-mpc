"""Owned persistent HTTP worker with a total local request deadline.

No retries or reconnect after failure. Terminating the client cannot retract a
remote request; callers must preserve uncertainty for motion already sent.
"""
import json
import math
import multiprocessing
import threading
import time

from .protocol import ExecutionError
from .transport import HttpTransport


def _http_worker(connection, url, timeout_s, announce=False):
    client=HttpTransport(url,timeout_s)
    try:
        if announce: connection.send_bytes(b'{"ready":true}')
        while True:
            request=json.loads(connection.recv_bytes(262144))
            try:
                value=client.health() if request['tool']=='health' else client(request['tool'],request['arguments'])
                payload=json.dumps(dict(ok=True,value=value),allow_nan=False).encode('utf-8')
                if len(payload)>262144:
                    raise ExecutionError('INVALID_RESPONSE')
            except Exception as error:
                code=error.code if isinstance(error,ExecutionError) else 'P1_UNAVAILABLE'
                payload=json.dumps(dict(ok=False,code=code)).encode('utf-8')
            connection.send_bytes(payload)
    except (EOFError,OSError,ValueError):
        pass
    finally:
        connection.close()


class ProcessTransport:
    def __init__(self, base_url, timeout_s=1.0):
        # Same URL/timeout validation as the direct transport; no network call.
        HttpTransport(base_url,timeout_s)
        self.base_url,self.timeout_s=base_url,timeout_s
        self._state_lock=threading.Lock()
        self._call_lock=threading.Lock()
        self._process=None
        self._connection=None
        self._closed=False
        self._calls=0

    def initialize(self, startup_timeout_s=10.):
        """Local worker handshake only; sends no HTTP or motion request.

        Explicit initialization separates process import/startup from ordinary
        request deadlines. The default lazy path retains its original behavior.
        """
        if type(startup_timeout_s) not in (int, float) or not math.isfinite(startup_timeout_s) or startup_timeout_s <= 0:
            raise ValueError('INVALID_STARTUP_TIMEOUT')
        deadline=time.monotonic()+startup_timeout_s
        if not self._call_lock.acquire(timeout=startup_timeout_s): raise ExecutionError('P1_UNAVAILABLE')
        try:
            with self._state_lock:
                if self._closed or self._process is not None: raise ExecutionError('P1_UNAVAILABLE')
                ctx=multiprocessing.get_context('spawn');parent,child=ctx.Pipe()
                process=ctx.Process(target=_http_worker,args=(child,self.base_url,self.timeout_s,True),daemon=True)
                try:process.start()
                except Exception:
                    parent.close();child.close();self._closed=True
                    raise ExecutionError('P1_UNAVAILABLE') from None
                child.close();self._connection,self._process=parent,process
            remaining=deadline-time.monotonic()
            if remaining<=0 or not parent.poll(remaining) or json.loads(parent.recv_bytes(1024))!={'ready':True}:
                self.close();raise ExecutionError('P1_UNAVAILABLE')
        except (EOFError,OSError,ValueError):
            self.close();raise ExecutionError('P1_UNAVAILABLE') from None
        finally:self._call_lock.release()

    def _request(self,tool,arguments):
        encoded=json.dumps(dict(tool=tool,arguments=arguments),allow_nan=False).encode('utf-8')
        if len(encoded)>262144:
            raise ExecutionError('REQUEST_TOO_LARGE')
        deadline=time.monotonic()+self.timeout_s
        # Queue waiting is included in the request deadline.
        if not self._call_lock.acquire(timeout=self.timeout_s):
            raise ExecutionError('P1_UNAVAILABLE')
        try:
            with self._state_lock:
                if self._closed:
                    raise ExecutionError('P1_UNAVAILABLE')
                if self._process is None:
                    ctx=multiprocessing.get_context('spawn')
                    parent,child=ctx.Pipe()
                    process=ctx.Process(target=_http_worker,args=(child,self.base_url,self.timeout_s),daemon=True)
                    try:
                        process.start()
                    except Exception:
                        parent.close();child.close()
                        self._closed=True
                        raise ExecutionError('P1_UNAVAILABLE') from None
                    child.close()
                    self._connection,self._process=parent,process
                connection=self._connection
                self._calls+=1
            connection.send_bytes(encoded)
            remaining=deadline-time.monotonic()
            if remaining<=0 or not connection.poll(remaining):
                self.close()
                raise ExecutionError('P1_UNAVAILABLE')
            reply=json.loads(connection.recv_bytes(262144))
            if reply.get('ok') is not True:
                code=reply.get('code')
                raise ExecutionError(code if code in {'P1_UNAVAILABLE','P1_REQUEST_REJECTED','INVALID_RESPONSE'} else 'P1_UNAVAILABLE')
            if not isinstance(reply.get('value'),dict):
                raise ExecutionError('INVALID_RESPONSE')
            return reply['value']
        except (EOFError,OSError,ValueError) as error:
            if isinstance(error,ExecutionError):
                raise
            self.close()
            raise ExecutionError('P1_UNAVAILABLE') from None
        finally:
            self._call_lock.release()

    def health(self):
        return self._request('health',{})

    def __call__(self,tool,arguments):
        return self._request(tool,arguments)

    def close(self):
        with self._state_lock:
            self._closed=True
            if self._process is not None:
                if self._process.is_alive():
                    self._process.terminate()
                self._process.join(.5)
                if self._process.is_alive():
                    self._process.kill();self._process.join(.5)
            if self._connection is not None:
                self._connection.close()
            return self._process is None or not self._process.is_alive()

    def snapshot(self):
        with self._state_lock:
            return dict(mode='spawned-http-process',closed=self._closed,calls=self._calls,
                        worker_alive=self._process is not None and self._process.is_alive())
