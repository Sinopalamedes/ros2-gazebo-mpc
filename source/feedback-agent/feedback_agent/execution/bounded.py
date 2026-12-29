"""Bounded caller-side waiting, not remote cancellation or thread termination.

Only the owner dispatches the next request. A timed-out daemon may finish its
single request, but cannot dispatch follow-up motion. Unknown motion effects
must therefore remain uncertain even after a successful stop observation.
"""
import queue
import threading
import time

from .protocol import ExecutionError


SAFE_ERRORS = {
    "BUSY", "STALE_EPISODE", "STALE_OBSERVATION", "INVALID_OBSERVATION",
    "INVALID_RESPONSE", "INVALID_ACTION_RESPONSE", "CONTRACT_MISMATCH",
    "REFERENCE_REQUIRED", "REFERENCE_START_MISMATCH", "REFERENCE_HEADING_MISMATCH",
    "INVALID_REFERENCE", "UNKNOWN_ACTION", "UNKNOWN_TARGET", "INVALID_ARGUMENT",
    "REQUEST_CONFLICT", "REQUEST_TOO_LARGE", "P1_REQUEST_REJECTED", "P1_UNAVAILABLE",
    "P1_CALL_FAILED", "ADAPTER_ALREADY_BOUND", "INVALID_TASK",
    "PROFILE_MISMATCH", "INVALID_EXECUTION_PROFILE", "OBSERVATION_CONFLICT",
    "POLICY_TIMEOUT", "POLICY_WORKER_ERROR", "POLICY_WORKER_EXITED", "POLICY_CLOSED",
    "POLICY_CONTEXT_TOO_LARGE", "INVALID_POLICY_TIMEOUT", "POLICY_CLOSED_OR_BUSY",
    "SESSION_UNAVAILABLE", "SESSION_METHOD_UNSUPPORTED", "FENCE_UNVERIFIED", "COMMAND_UNCERTAIN",
    "SESSION_REVOKED", "SESSION_UNKNOWN", "REQUEST_CAPACITY",
}
DEFINITE_REJECTIONS = SAFE_ERRORS - {
    "INVALID_RESPONSE", "INVALID_ACTION_RESPONSE", "P1_REQUEST_REJECTED",
    "P1_UNAVAILABLE", "P1_CALL_FAILED",
    "COMMAND_UNCERTAIN", "FENCE_UNVERIFIED",
}


class InterruptedCall(Exception):
    def __init__(self, code, uncertain=False):
        self.code, self.uncertain = code, uncertain
        super().__init__(code)


def bounded_call(function, *, timeout_s, check=lambda: None, motion=False):
    """Wait on a single isolated I/O call; check may raise before/during wait."""
    check()  # No thread and no side effect if already cancelled/expired.
    replies = queue.Queue(maxsize=1)

    def worker():
        try:
            replies.put((True, function()))
        except Exception as error:
            code = error.code if isinstance(error, ExecutionError) else str(error)
            replies.put((False, code if code in SAFE_ERRORS else "ENVIRONMENT_ERROR"))

    deadline = time.monotonic() + timeout_s
    try:
        threading.Thread(target=worker, daemon=True, name="p2-bounded-io").start()
        while True:
            try:
                check()
            except InterruptedCall as error:
                raise InterruptedCall(error.code, uncertain=motion) from None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise InterruptedCall("IO_TIMEOUT", uncertain=motion)
            try:
                ok, result = replies.get(timeout=min(.01, remaining))
            except queue.Empty:
                continue
            if not ok:
                raise InterruptedCall(result, uncertain=motion and result not in DEFINITE_REJECTIONS)
            return result
    except KeyboardInterrupt:
        raise InterruptedCall("CANCELLED", uncertain=motion) from None
