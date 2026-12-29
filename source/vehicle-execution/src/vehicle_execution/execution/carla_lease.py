"""Process/thread-exclusive local CARLA control source; reentrant per thread.

Cooperating entry points only. This is not protection against arbitrary clients
that tick CARLA without acquiring the lease.
"""
from contextlib import contextmanager
from pathlib import Path
import os
import threading

LEASE_PATH=Path(__file__).resolve().parents[3]/'.runtime'/'carla-control.lock'
_guard=threading.Lock()
_owner=None
_depth=0
_handle=None


class ControlSourceBusy(ValueError):
    pass


@contextmanager
def control_lease():
    global _owner,_depth,_handle
    thread=threading.get_ident()
    with _guard:
        if _owner is not None and _owner!=thread:raise ControlSourceBusy('CONTROL_SOURCE_BUSY')
        if _owner is None:
            LEASE_PATH.parent.mkdir(parents=True,exist_ok=True)
            handle=LEASE_PATH.open('a+b')
            if handle.seek(0,2)==0:handle.write(b'0');handle.flush()
            handle.seek(0)
            try:
                if os.name=='nt':
                    import msvcrt
                    msvcrt.locking(handle.fileno(),msvcrt.LK_NBLCK,1)
                else:
                    import fcntl
                    fcntl.flock(handle.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            except OSError:
                handle.close();raise ControlSourceBusy('CONTROL_SOURCE_BUSY') from None
            _handle=handle;_owner=thread
        _depth+=1
    try:yield
    finally:
        with _guard:
            _depth-=1
            if not _depth:
                try:
                    _handle.seek(0)
                    if os.name=='nt':
                        import msvcrt
                        msvcrt.locking(_handle.fileno(),msvcrt.LK_UNLCK,1)
                    else:
                        import fcntl
                        fcntl.flock(_handle.fileno(),fcntl.LOCK_UN)
                finally:_handle.close();_handle=None;_owner=None
