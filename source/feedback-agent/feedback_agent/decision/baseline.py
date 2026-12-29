"""M0 task supervisor: deterministic waiting and bounded reference recovery.

This supervisor never invokes a language model or trains a policy. Optional
reference preparation runs before motion; only this owner advances the task.
Both local and P1 adapters use the same task progression and data schema.
"""
import copy
from dataclasses import asdict, dataclass
import math
import time
from uuid import uuid4

from ..domain.budget import Budget
from ..domain.evidence import EvidenceStore
from ..execution.bounded import bounded_call, InterruptedCall
from ..execution.protocol import TERMINAL
from ..observability.trace import TraceRecorder
from ..planning.mission import decompose
from .recovery import RuleRecovery


@dataclass(frozen=True)
class SupervisorConfig:
    io_timeout_s: float = 2.0
    cleanup_timeout_s: float = 4.0
    poll_interval_s: float = .01
    observation_max_age_s: float = 2.0
    planning_timeout_s: float | None = None

    def __post_init__(self):
        for key,value in asdict(self).items():
            if key=='planning_timeout_s' and value is None:continue
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError("INVALID_SUPERVISOR_CONFIG")
            if key=='planning_timeout_s' and value>30:raise ValueError('INVALID_SUPERVISOR_CONFIG')


def run_baseline(task, environment, budget=Budget(), *, config=SupervisorConfig(),
                 cancelled=lambda: False, journal=None, recovery=True, recovery_policy=None,
                 state_snapshot=None, prepare_reference=None):
    started = time.monotonic()
    recorder = TraceRecorder(journal)
    identity = (environment.run_id, environment.episode_id)
    evidence = EvidenceStore(identity[1], ttl=config.observation_max_age_s)
    verified = []
    action = None
    current = None
    calls = recoveries = steps = 0
    phase = None
    state, reason = "failed", "ENVIRONMENT_ERROR"
    uncertain = False
    last_observation = None
    frame_id = None
    recovery_policy = recovery_policy if recovery_policy is not None else RuleRecovery()

    def check():
        if cancelled():
            raise InterruptedCall("CANCELLED")
        if time.monotonic() - started >= budget.seconds:
            raise InterruptedCall("TIME_LIMIT")
        if state_snapshot is not None:
            snapshot = state_snapshot()
            if (snapshot.get("run_id"), snapshot.get("episode_id")) != identity:
                raise InterruptedCall("STALE_EPISODE")
            if snapshot.get("usable") is not True:
                raise InterruptedCall("STATE_UNAVAILABLE")

    def record(event, **fields):
        recorder.record(event, **fields)

    def enter(value):
        nonlocal phase
        if phase != value:
            phase = value
            record("phase", phase=value, point_id=current)

    def observe():
        nonlocal last_observation, frame_id
        value = bounded_call(lambda: environment.observe(identity[1]),
                             timeout_s=config.io_timeout_s, check=check)
        if not isinstance(value, dict):
            raise InterruptedCall("INVALID_OBSERVATION")
        if (value.get("run_id"), value.get("episode_id")) != identity:
            raise InterruptedCall("STALE_EPISODE")
        if value.get("validity") != "valid":
            raise InterruptedCall("STALE_OBSERVATION")
        if value.get("contract_version") != "0.1":
            raise InterruptedCall("CONTRACT_MISMATCH")
        if not isinstance(value.get("frame_id"), str) or not value["frame_id"]:
            raise InterruptedCall("INVALID_OBSERVATION")
        if frame_id is not None and frame_id != value["frame_id"]:
            raise InterruptedCall("CONTRACT_MISMATCH")
        frame_id = value["frame_id"]
        try:
            numbers = [value["sim_time_s"], value["received_monotonic_s"]]
            numbers += [value["vehicle_state"][key] for key in ("x_m", "y_m", "yaw_rad", "speed_mps")]
            if (any(type(n) not in (int, float) or not math.isfinite(n) for n in numbers)
                    or value["vehicle_state"]["speed_mps"] < 0
                    or not isinstance(value["observation_id"], str) or not value["observation_id"]
                    or not 0 <= time.monotonic() - value["received_monotonic_s"] <= config.observation_max_age_s):
                raise ValueError()
        except (KeyError, TypeError, ValueError):
            raise InterruptedCall("INVALID_OBSERVATION") from None
        if last_observation and value["sim_time_s"] < last_observation["sim_time_s"]:
            raise InterruptedCall("STALE_EPISODE")
        evidence.add("vehicle_state", value["vehicle_state"], value["observation_id"],
                     value["received_monotonic_s"], identity[1], sample_id=value["observation_id"])
        if any(r["validity"] == "conflict" and r.get("sample_id") == value["observation_id"]
               for r in evidence.context(time.monotonic())):
            raise InterruptedCall("OBSERVATION_CONFLICT")
        last_observation = copy.deepcopy(value)
        return value

    def execute(tool, arguments, *, decision=False):
        nonlocal calls, uncertain
        if decision:
            if calls >= budget.calls:
                raise InterruptedCall("CALL_LIMIT")
            calls += 1
        request_id = str(uuid4())
        before = copy.deepcopy(last_observation)
        motion = tool in {"navigate_to", "request_replan"}
        record("intent", tool=tool, arguments=arguments, request_id=request_id)
        dispatched_at = time.monotonic()
        result = None
        after = None
        error_code = None
        try:
            result = bounded_call(lambda: environment.execute(tool, arguments, request_id),
                                  timeout_s=config.io_timeout_s, check=check, motion=motion)
            if not isinstance(result, dict):
                raise InterruptedCall("INVALID_RESPONSE", uncertain=motion)
            record("result", result=result)
            after = observe()
        except InterruptedCall as error:
            uncertain = uncertain or error.uncertain
            error_code = error.code
            after = None
            raise
        finally:
            # Missing/uncertain results stay missing, never synthetic failure labels.
            record("transition", transition=dict(
                schema_version="p2-transition-0.1", runtime_id="m0-rule-baseline",
                run_id=identity[0], episode_id=identity[1], task_id=task.task_id,
                step_id=f"visit-{len(verified) + 1}", point_id=current,
                request_id=request_id, action_id=(result or {}).get("action_id", (action or {}).get("action_id")),
                tool=tool, arguments=arguments, observation_before=before,
                observation_after=after, result=result,
                duration_wall_s=time.monotonic() - dispatched_at,
                duration_sim_s=None if not before or not after else after["sim_time_s"] - before["sim_time_s"],
                result_status="unknown" if uncertain else "observed" if result is not None else "missing",
                error_code=error_code,
            ))
        return result

    try:
        record("mission", runtime_id="m0-rule-baseline", steps=[asdict(s) for s in decompose(task)],
               run_id=identity[0], episode_id=identity[1])
        bounded_call(lambda: environment.bind_task(task), timeout_s=config.io_timeout_s, check=check)
        for _ in range(budget.steps):
            steps += 1
            check()
            observe()
            if len(verified) == len(task.points):
                enter("VERIFYING_TASK")
                result = execute("finish_task", {"task_id": task.task_id})
                if result.get("goal_verified") is not True:
                    raise InterruptedCall("GOAL_NOT_VERIFIED")
                state, reason = "completed", "GOAL_VERIFIED"
                break
            point = task.points[len(verified)]
            if point != current:
                current, action = point, None
            if action is None:
                if prepare_reference is not None:
                    enter("PLANNING")
                    try:
                        plan = bounded_call(lambda: prepare_reference(current, copy.deepcopy(last_observation)),
                                            timeout_s=config.planning_timeout_s or config.io_timeout_s, check=check)
                    except InterruptedCall as error:
                        if error.code=='IO_TIMEOUT' and config.planning_timeout_s is not None:
                            raise InterruptedCall('PLANNING_TIMEOUT') from None
                        raise
                    check()
                    record("path_plan", point_id=current, plan=plan)
                    if plan.get("status") != "found":
                        raise InterruptedCall("PATH_NOT_FOUND")
                enter("SUBMITTING")
                action = execute("navigate_to", {"point_id": current}, decision=True)
                if (not isinstance(action.get("action_id"), str) or not action["action_id"]
                        or action.get("state") not in {"accepted", "running"}):
                    uncertain = True
                    raise InterruptedCall("COMMAND_UNCERTAIN", uncertain=True)
                record("action_bound", step_id=f"visit-{len(verified)+1}", point_id=current,
                       action_id=action["action_id"])
            if action["state"] in {"accepted", "running"}:
                enter("WAITING_ACTION")
                status = execute("get_action", {"action_id": action["action_id"]})
                if status.get("action_id") != action["action_id"] or status.get("state") not in TERMINAL | {"accepted", "running"}:
                    raise InterruptedCall("INVALID_ACTION_RESPONSE")
                action = dict(status, point_id=current)
                if action["state"] in {"accepted", "running"}:
                    # Cancel-aware local pacing, without an extra model call.
                    until = time.monotonic() + config.poll_interval_s
                    while time.monotonic() < until:
                        check()
                        time.sleep(min(.01, max(0, until-time.monotonic())))
                    continue
            if action["state"] == "succeeded":
                record("passive_decision", trigger="ACTION_SUCCEEDED", decision="VERIFY_CHECKPOINT",
                       point_id=current, action_id=action["action_id"])
                enter("VERIFYING_STEP")
                if action.get("goal_verified") is not True:
                    raise InterruptedCall("GOAL_NOT_VERIFIED")
                result = execute("inspect_checkpoint", {"point_id": current})
                if result.get("point_id") != current or result.get("goal_verified") is not True:
                    raise InterruptedCall("GOAL_NOT_VERIFIED")
                verified.append(current)
                record("step_verified", point_id=current, action_id=action["action_id"])
                continue
            record("passive_decision", trigger="ACTION_" + action["state"].upper(),
                   reason_code=action.get("reason_code"), decision="CHOOSE_RECOVERY" if recovery and action["state"] == "failed" else "STOP_TASK",
                   point_id=current, action_id=action["action_id"])
            if action["state"] == "failed" and recovery:
                if recoveries >= budget.recoveries:
                    raise InterruptedCall("RECOVERY_LIMIT")
                if calls >= budget.calls:
                    raise InterruptedCall("CALL_LIMIT")
                calls += 1
                enter("CHOOSING_RECOVERY")
                context = dict(action=copy.deepcopy(action), observation=copy.deepcopy(last_observation),
                               evidence=evidence.context(time.monotonic()), verified=list(verified),
                               point_id=current, legal_skills=["RETRY_REFERENCE", "ABORT"],
                               recoveries_remaining=budget.recoveries-recoveries)
                if state_snapshot is not None:
                    context["state_snapshot"] = copy.deepcopy(state_snapshot())
                skill = bounded_call(lambda: recovery_policy.decide(context, config.io_timeout_s),
                                     timeout_s=config.io_timeout_s, check=check)
                if skill not in ("RETRY_REFERENCE", "ABORT"):
                    raise InterruptedCall("INVALID_RECOVERY")
                record("recovery_decision", skill=skill, legal_skills=context["legal_skills"])
                if skill == "ABORT":
                    raise InterruptedCall("POLICY_STOP")
                enter("RECOVERING_REFERENCE")
                # NO_PROGRESS is an execution fact, not a diagnosed obstacle.
                recoveries += 1
                previous_id = action["action_id"]
                action = execute("request_replan", {"action_id": previous_id})
                if (not isinstance(action.get("action_id"), str) or not action["action_id"]
                        or action["action_id"] == previous_id or action.get("state") not in {"accepted", "running"}):
                    uncertain = True
                    raise InterruptedCall("COMMAND_UNCERTAIN", uncertain=True)
                record("action_bound", step_id=f"visit-{len(verified)+1}", point_id=current,
                       action_id=action["action_id"], replaces=previous_id)
                continue
            raise InterruptedCall("ACTION_" + action["state"].upper())
        else:
            raise InterruptedCall("STEP_LIMIT")
    except InterruptedCall as error:
        uncertain = uncertain or error.uncertain
        reason = error.code
        state = ("command_uncertain" if uncertain else "cancelled" if reason == "CANCELLED"
                 else "budget_exhausted" if reason in {"TIME_LIMIT", "STEP_LIMIT", "CALL_LIMIT", "RECOVERY_LIMIT"}
                 else "failed")
        passive = reason.startswith("ACTION_") or reason in {
            "STATE_UNAVAILABLE", "STALE_EPISODE", "STALE_OBSERVATION", "INVALID_OBSERVATION",
            "OBSERVATION_CONFLICT", "INVALID_ACTION_RESPONSE", "GOAL_NOT_VERIFIED"}
        record("execution_decision", source="active" if reason == "CANCELLED" else "passive" if passive else "supervision",
               trigger=reason, decision="STOP_AND_VERIFY", point_id=current)
    except OSError:
        state, reason = "failed", "JOURNAL_ERROR"
    except KeyboardInterrupt:
        state, reason = "cancelled", "CANCELLED"
    except Exception:
        state, reason = "failed", "ENVIRONMENT_ERROR"
    finally:
        primary_reason = reason
        observed_stop = False
        cleanup_started = time.monotonic()
        try:
            # Separate allowance/channel. This is not a remote cancellation fence.
            stopped = bounded_call(lambda: environment.stop_vehicle(str(uuid4()), identity[1]),
                                   timeout_s=config.cleanup_timeout_s)
            remaining = config.cleanup_timeout_s - (time.monotonic() - cleanup_started)
            if remaining > 0:
                cleanup_observe = getattr(environment,"cleanup_observe",environment.observe)
                observed = bounded_call(lambda: cleanup_observe(identity[1]), timeout_s=remaining)
                speed = observed["vehicle_state"]["speed_mps"]
                stamp = observed["received_monotonic_s"]
                observed_stop = (stopped.get("stop_verified") is True and observed.get("validity") == "valid"
                                 and (observed.get("run_id"), observed.get("episode_id")) == identity
                                 and observed.get("contract_version") == "0.1"
                                 and (frame_id is None or observed.get("frame_id") == frame_id)
                                 and type(stamp) in (int, float) and math.isfinite(stamp)
                                 and 0 <= time.monotonic()-stamp <= config.observation_max_age_s
                                 and type(speed) in (int, float) and math.isfinite(speed)
                                 and 0 <= speed <= getattr(environment, "stop_speed", 0.0))
        except Exception:
            observed_stop = False
        stop_verified = observed_stop and not uncertain
        if not stop_verified:
            state, reason = ("command_uncertain", "COMMAND_UNCERTAIN") if uncertain else ("failed", "STOP_UNVERIFIED")
        fields = dict(stop_verified=stop_verified, observed_stop_verified=observed_stop,
                      command_uncertain=uncertain)
        try:
            record("cleanup", **fields)
        except Exception:
            recorder.events.append(dict(index=len(recorder.events), event="cleanup", **fields))
            state, reason = "failed", "JOURNAL_ERROR"
    return dict(state=state, reason=reason, primary_reason=primary_reason,
                runtime_id="m0-rule-baseline", model_id="no-model-rule-baseline",
                calls=calls, steps=steps, recoveries=recoveries, verified=verified,
                command_uncertain=uncertain, stop_verified=stop_verified,
                elapsed_s=time.monotonic()-started, budget=asdict(budget),
                supervisor=asdict(config), trace=recorder.events)
