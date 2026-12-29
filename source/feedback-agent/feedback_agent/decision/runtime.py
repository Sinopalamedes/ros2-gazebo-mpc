"""Responsibility-separated local agent module."""
from dataclasses import asdict
import time
from uuid import uuid4
from ..domain.budget import Budget
from ..domain.evidence import EvidenceStore
from ..domain.actions import validate_decision
from ..observability.trace import TraceRecorder
from ..planning.mission import decompose
from ..execution.protocol import Environment, ExecutionError

def run(task, environment: Environment, policy, budget=Budget(), cancelled=lambda: False, clock=time.monotonic, journal=None):
    started = clock()
    recorder = TraceRecorder(journal)
    trace = recorder.events
    store = EvidenceStore(environment.episode_id)
    calls = recoveries = 0
    action = None
    last = {}
    verified_points = set()
    state, reason = "failed", "STEP_LIMIT"

    record = recorder.record

    try:
        environment.bind_task(task)
        record("mission", steps=[asdict(step) for step in decompose(task)])
        for step in range(budget.steps):
            if cancelled():
                state, reason = "cancelled", "CANCELLED"
                break
            if clock() - started >= budget.seconds or calls >= budget.calls:
                state, reason = "budget_exhausted", "BUDGET_LIMIT"
                break
            observation = environment.observe(environment.episode_id)
            if observation.get("validity") != "valid":
                reason = "STALE_OBSERVATION"
                break
            store.add("vehicle_state", observation["vehicle_state"], observation["observation_id"],
                      observation["received_monotonic_s"], environment.episode_id)
            context = dict(task=asdict(task), observation=observation, evidence=store.context(clock()),
                           action=action, last_result=last, verified=sorted(verified_points))
            record("context", context=context)
            calls += 1
            try:
                decision = policy.decide(context, max(0.001, budget.seconds - (clock() - started)))
            except Exception:
                reason = "MODEL_UNAVAILABLE"
                break
            if cancelled():
                state, reason = "cancelled", "CANCELLED"
                break
            if clock() - started >= budget.seconds:
                state, reason = "budget_exhausted", "TIME_LIMIT"
                break
            try:
                tool, args = validate_decision(decision)
                remaining = [point for point in task.points if point not in verified_points]
                if "point_id" in args and args["point_id"] not in task.points:
                    raise ValueError("TARGET_OUTSIDE_TASK")
                if tool == "navigate_to" and (not remaining or args["point_id"] != remaining[0]):
                    raise ValueError("MISSION_DEPENDENCY_NOT_MET")
                if tool == "finish_task" and args["task_id"] != task.task_id:
                    raise ValueError("TASK_MISMATCH")
            except ValueError:
                record("rejected", reason="INVALID_DECISION")
                reason = "INVALID_DECISION"
                break
            if tool == "request_replan":
                if recoveries >= budget.recoveries:
                    state, reason = "budget_exhausted", "RECOVERY_LIMIT"
                    break
                recoveries += 1
            request_id = str(uuid4())
            record("intent", tool=tool, arguments=args, request_id=request_id)
            last = environment.execute(tool, args, request_id)
            record("result", result=last)
            if tool == "inspect_checkpoint" and last.get("goal_verified") is True:
                verified_points.add(args["point_id"])
            if "action_id" in last:
                action = last
            if tool == "finish_task":
                state = "completed" if last.get("goal_verified") is True else "failed"
                reason = "GOAL_VERIFIED" if state == "completed" else "GOAL_NOT_VERIFIED"
                break
            if tool == "stop_vehicle":
                reason = "POLICY_STOP"
                break
        else:
            state, reason = "budget_exhausted", "STEP_LIMIT"
    except Exception as error:
        state, reason = "failed", "ENVIRONMENT_ERROR"
        # Preserve bounded contract failures, never raw transport text.
        if isinstance(error, ExecutionError):
            reason = error.code
    finally:
        # Mandatory cleanup has a separate allowance, including when budget is zero.
        try:
            stopped = environment.stop_vehicle(str(uuid4()), environment.episode_id)
            observed = environment.observe(environment.episode_id)
            verified = (stopped.get("stop_verified") is True and observed.get("validity") == "valid"
                        and observed["vehicle_state"]["speed_mps"] <= getattr(environment, "stop_speed", 0.0))
        except Exception:
            verified = False
        try:
            record("cleanup", stop_verified=verified)
        except OSError:
            trace.append(dict(index=len(trace), event="cleanup", stop_verified=verified))
            state, reason = "failed", "JOURNAL_ERROR"
        if not verified:
            state, reason = "failed", "STOP_UNVERIFIED"
    return dict(state=state, reason=reason, calls=calls, recoveries=recoveries,
                elapsed_s=clock() - started, model_id=policy.model_id, budget=asdict(budget), trace=trace)


