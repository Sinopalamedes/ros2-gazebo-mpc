"""Local mechanism comparisons; no model effectiveness claim."""
import json
from ..decision.policies import RulePolicy, JsonModel
from ..decision.runtime import run
from ..domain.tasks import parse_task
from ..execution.script import ScriptEnvironment
from ..decision.baseline import run_baseline, SupervisorConfig

def evaluate(repeats):
    rows = []
    for scenario in ("normal", "recoverable", "unrecoverable", "stale"):
        for policy_name in ("rule", "basic_stub", "evidence_stub"):
            for repetition in range(repeats):
                reference = RulePolicy(recovery=policy_name != "basic_stub")
                policy = reference if policy_name == "rule" else JsonModel(
                    lambda context, timeout, reference=reference: json.dumps(reference.decide(context, timeout)))
                result = run(parse_task("前往A"), ScriptEnvironment(scenario), policy)
                rows.append(dict(scenario=scenario, policy=policy_name, repetition=repetition, **result))
    summary = []
    for name in ("rule", "basic_stub", "evidence_stub"):
        group = [r for r in rows if r["policy"] == name]
        summary.append(dict(policy=name, runs=len(group), completed=sum(r["state"] == "completed" for r in group),
                            calls=sum(r["calls"] for r in group),
                            failures={reason: sum(r["reason"] == reason for r in group)
                                      for reason in sorted({r["reason"] for r in group if r["state"] != "completed"})},
                            tokens=None, cost=None))
    return dict(kind="local-mechanism-only", model_effectiveness="not_evaluated", summary=summary, runs=rows)


def evaluate_baseline(repeats):
    """Recovery on/off sanity comparison; no learned-policy benefit claim."""
    if type(repeats) is not int or not 1 <= repeats <= 100:
        raise ValueError("INVALID_REPEATS")
    rows = []
    for scenario in ("normal", "recoverable", "unrecoverable", "stale"):
        for recovery in (False, True):
            for repetition in range(repeats):
                result = run_baseline(parse_task("前往A"), ScriptEnvironment(scenario),
                                      recovery=recovery, config=SupervisorConfig(poll_interval_s=.001))
                rows.append(dict(scenario=scenario, policy="rule-recovery" if recovery else "rule-no-recovery",
                                 repetition=repetition, **result))
    summary = []
    for policy in ("rule-no-recovery", "rule-recovery"):
        group = [row for row in rows if row["policy"] == policy]
        summary.append(dict(policy=policy, runs=len(group), completed=sum(r["state"] == "completed" for r in group),
                            stop_unverified=sum(not r["stop_verified"] for r in group),
                            calls=sum(r["calls"] for r in group),
                            failures={reason: sum(r["reason"] == reason for r in group)
                                      for reason in sorted({r["reason"] for r in group if r["state"] != "completed"})}))
    return dict(kind="m0-baseline-mechanism-only", model_effectiveness="not_evaluated", summary=summary, runs=rows)

