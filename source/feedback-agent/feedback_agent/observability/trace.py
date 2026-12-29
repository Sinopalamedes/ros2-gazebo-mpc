"""Responsibility-separated local agent module."""
import json
from ..domain.actions import validate_decision


class TraceRecorder:
    def __init__(self, journal=None):
        self.events = []
        self.journal = journal

    def record(self, event, **fields):
        entry = json.loads(json.dumps(dict(index=len(self.events), event=event, **fields),
                                      ensure_ascii=False, allow_nan=False))
        if self.journal is not None:
            self.journal.write(json.dumps(entry, ensure_ascii=False, allow_nan=False) + "\n")
            self.journal.flush()
        self.events.append(entry)

def audit_trace(trace, *, allowed_points=None):
    """Offline replay of the event log, without repeating any motion.

    Incomplete intent/result pairs are reported, so a partial journal cannot
    masquerade as a completed run. This checks structure, not authenticity.
    """
    pending = False
    tools = []
    for index, event in enumerate(trace):
        if event.get("index") != index:
            raise ValueError("INVALID_TRACE_INDEX")
        if event["event"] == "intent":
            if pending:
                raise ValueError("MISSING_RESULT")
            decision={"tool": event["tool"], "arguments": event["arguments"]}
            if allowed_points is None:validate_decision(decision)
            else:validate_decision(decision, allowed_points=allowed_points)
            pending = True
            tools.append(event["tool"])
        elif event["event"] == "result":
            if not pending:
                raise ValueError("UNEXPECTED_RESULT")
            pending = False
    return dict(events=len(trace), tools=tools, incomplete_action=pending,
                stop_verified=bool(trace and trace[-1].get("event") == "cleanup"
                                   and trace[-1].get("stop_verified") is True))


