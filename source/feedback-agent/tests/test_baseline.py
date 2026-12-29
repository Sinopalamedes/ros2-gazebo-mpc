"""M0 task progression, bounded supervision and data integrity, not RL efficacy."""
import io
import json
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
import unittest

from feedback_agent.core import Budget, EvidenceStore, parse_task, audit_trace
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.execution.script import ScriptEnvironment
from feedback_agent.evaluation.runner import evaluate_baseline


FAST = SupervisorConfig(io_timeout_s=.1, cleanup_timeout_s=.1, poll_interval_s=.001)


class BaselineTests(unittest.TestCase):
    def test_multistep_waiting_does_not_spend_policy_budget(self):
        result = run_baseline(parse_task("前往A然后B"), ScriptEnvironment(),
                              Budget(calls=2), config=FAST)
        self.assertEqual(result["state"], "completed", result["reason"])
        self.assertEqual(result["verified"], ["A", "B"])
        self.assertEqual(result["calls"], 2)
        trace = result["trace"]
        a_done = next(i for i, e in enumerate(trace) if e["event"] == "step_verified" and e["point_id"] == "A")
        b_sent = next(i for i, e in enumerate(trace) if e["event"] == "intent" and e["tool"] == "navigate_to" and e["arguments"]["point_id"] == "B")
        self.assertLess(a_done, b_sent)
        self.assertTrue(audit_trace(trace)["stop_verified"])

    def test_recovery_is_bounded_and_optional(self):
        for scenario, enabled, state in (("recoverable", True, "completed"),
                                          ("unrecoverable", True, "budget_exhausted"),
                                          ("recoverable", False, "failed")):
            with self.subTest(scenario=scenario, enabled=enabled):
                result = run_baseline(parse_task("前往A"), ScriptEnvironment(scenario),
                                      config=FAST, recovery=enabled)
                self.assertEqual(result["state"], state, result["reason"])
                self.assertEqual(result["recoveries"], 1 if enabled else 0)
                self.assertTrue(result["stop_verified"])

    def test_succeeded_flag_without_goal_evidence_does_not_advance(self):
        class FalseSuccess(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                value = super().get_action(*args, **kwargs)
                value["goal_verified"] = False
                return value
        result = run_baseline(parse_task("前往A然后B"), FalseSuccess(), config=FAST)
        self.assertEqual(result["reason"], "GOAL_NOT_VERIFIED")
        self.assertEqual(result["verified"], [])
        self.assertFalse(any(e["event"] == "intent" and e["arguments"].get("point_id") == "B" for e in result["trace"]))

    def test_foreign_action_and_episode_are_rejected(self):
        class ForeignAction(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                return dict(super().get_action(*args, **kwargs), action_id="other")
        class ForeignEpisode(ScriptEnvironment):
            def observe(self, *args):
                return dict(super().observe(*args), episode_id="other")
        for env, reason in ((ForeignAction(), "INVALID_ACTION_RESPONSE"), (ForeignEpisode(), "STALE_EPISODE")):
            result = run_baseline(parse_task("前往A"), env, config=FAST)
            self.assertIn(reason, (result["reason"], result["primary_reason"]))
            self.assertNotEqual(result["state"], "completed")

    def test_cancel_while_read_is_blocked_uses_separate_cleanup(self):
        blocked, release, cancel, stopped = (threading.Event() for _ in range(4))
        class BlockedRead(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                blocked.set()
                release.wait(2)
                return super().get_action(*args, **kwargs)
            def stop_vehicle(self, *args):
                stopped.set()
                return super().stop_vehicle(*args)
        def trigger():
            blocked.wait(1)
            cancel.set()
        thread = threading.Thread(target=trigger)
        thread.start()
        try:
            began = time.monotonic()
            result = run_baseline(parse_task("前往A"), BlockedRead(), config=FAST, cancelled=cancel.is_set)
            self.assertEqual(result["state"], "cancelled")
            self.assertTrue(stopped.is_set())
            self.assertTrue(result["stop_verified"])
            self.assertLess(time.monotonic()-began, .6)
        finally:
            release.set()
            thread.join(1)

    def test_timed_out_read_returns_without_waiting_for_worker(self):
        release = threading.Event()
        class BlockedRead(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                release.wait(2)
                return super().get_action(*args, **kwargs)
        try:
            began = time.monotonic()
            result = run_baseline(parse_task("前往A"), BlockedRead(), config=FAST)
            self.assertEqual(result["reason"], "IO_TIMEOUT")
            self.assertTrue(result["stop_verified"])
            self.assertLess(time.monotonic()-began, .6)
        finally:
            release.set()

    def test_late_motion_never_claims_verified_stop_or_retries(self):
        release, finished = threading.Event(), threading.Event()
        class LateMotion(ScriptEnvironment):
            submissions = 0
            def execute(self, tool, args, request_id):
                if tool == "navigate_to":
                    self.submissions += 1
                    release.wait(2)
                    try:
                        return super().execute(tool, args, request_id)
                    finally:
                        finished.set()
                return super().execute(tool, args, request_id)
        env = LateMotion()
        try:
            result = run_baseline(parse_task("前往A然后B"), env, config=FAST)
            self.assertEqual(result["state"], "command_uncertain")
            self.assertFalse(result["stop_verified"])
            self.assertTrue(result["trace"][-1]["observed_stop_verified"])
            self.assertEqual(env.submissions, 1)
            transition = next(e["transition"] for e in result["trace"] if e["event"] == "transition")
            self.assertEqual(transition["result_status"], "unknown")
            self.assertIsNone(transition["observation_after"])
            self.assertTrue(audit_trace(result["trace"])["incomplete_action"])
        finally:
            release.set()
            finished.wait(1)
            env.stop_vehicle("test-owned-cleanup", env.episode_id)

    def test_blocked_recovery_policy_can_be_cancelled_without_new_motion(self):
        entered, release, cancel = (threading.Event() for _ in range(3))
        class SlowPolicy:
            def decide(self, context, timeout_s):
                entered.set()
                release.wait(2)
                return "RETRY_REFERENCE"
        def trigger():
            entered.wait(1)
            cancel.set()
        thread = threading.Thread(target=trigger)
        thread.start()
        env = ScriptEnvironment("recoverable")
        try:
            result = run_baseline(parse_task("前往A"), env, config=FAST,
                                  recovery_policy=SlowPolicy(), cancelled=cancel.is_set)
            self.assertEqual(result["state"], "cancelled")
            self.assertTrue(result["stop_verified"])
            self.assertEqual(len(env.actions), 1)
        finally:
            release.set()
            thread.join(1)

    def test_invalid_recovery_proposal_is_rejected(self):
        class InvalidPolicy:
            def decide(self, context, timeout_s):
                return "DRIVE_TO_B"
        env = ScriptEnvironment("recoverable")
        result = run_baseline(parse_task("前往A"), env, config=FAST, recovery_policy=InvalidPolicy())
        self.assertEqual(result["reason"], "INVALID_RECOVERY")
        self.assertEqual(len(env.actions), 1)

    def test_budgets_and_pre_cancel_do_not_move(self):
        for budget, cancel in ((Budget(steps=0), False), (Budget(calls=0), False), (Budget(), True)):
            env = ScriptEnvironment()
            result = run_baseline(parse_task("前往A"), env, budget, config=FAST, cancelled=lambda: cancel)
            self.assertEqual(env.actions, {})
            self.assertTrue(result["stop_verified"])

    def test_stale_cleanup_observation_cannot_verify_stop(self):
        class StaleStop(ScriptEnvironment):
            stopping = False
            def stop_vehicle(self, *args):
                result = super().stop_vehicle(*args)
                self.stopping = True
                return result
            def observe(self, *args):
                value = super().observe(*args)
                if self.stopping:
                    value["received_monotonic_s"] = 0
                return value
        result = run_baseline(parse_task("前往A"), StaleStop(), config=FAST)
        self.assertEqual(result["reason"], "STOP_UNVERIFIED")

    def test_recovery_policy_deadline_and_error_redaction(self):
        release = threading.Event()
        class NeverReturns:
            def decide(self, context, timeout_s):
                release.wait(2)
                return "RETRY_REFERENCE"
        env = ScriptEnvironment("recoverable")
        try:
            result = run_baseline(parse_task("前往A"), env, config=FAST, recovery_policy=NeverReturns())
            self.assertEqual(result["reason"], "IO_TIMEOUT")
            self.assertEqual(len(env.actions), 1)
            self.assertTrue(result["stop_verified"])
        finally:
            release.set()
        class Broken:
            def decide(self, context, timeout_s):
                raise RuntimeError("credential-secret")
        result = run_baseline(parse_task("前往A"), ScriptEnvironment("recoverable"), config=FAST, recovery_policy=Broken())
        self.assertEqual(result["reason"], "ENVIRONMENT_ERROR")
        self.assertNotIn("credential-secret", str(result))

    def test_cli_refuses_overlapping_artifacts_before_execution(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"same.jsonl"
            result = subprocess.run([sys.executable, "-m", "feedback_agent", "--journal", str(path),
                                     "--output", str(path)], capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 2)
            self.assertFalse(path.exists())

    def test_baseline_evaluation_keeps_failures_and_names_rule_strategies(self):
        result = evaluate_baseline(1)
        self.assertEqual(len(result["runs"]), 8)
        self.assertEqual([r["completed"] for r in result["summary"]], [1, 2])
        self.assertEqual(result["model_effectiveness"], "not_evaluated")
        self.assertTrue(any(row["state"] != "completed" for row in result["runs"]))

    def test_cli_failed_task_has_nonzero_exit_and_saved_result(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"failed.json"
            result = subprocess.run([sys.executable, "-m", "feedback_agent", "--scenario", "unrecoverable",
                                     "--poll-interval", ".001", "--output", str(path)],
                                    capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 1)
            report = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(report["reason"], "RECOVERY_LIMIT")
            self.assertTrue(report["stop_verified"])

    def test_transition_data_matches_journal_and_has_no_hidden_labels(self):
        journal = io.StringIO()
        result = run_baseline(parse_task("前往A"), ScriptEnvironment("recoverable"), config=FAST, journal=journal)
        persisted = [json.loads(line) for line in journal.getvalue().splitlines()]
        self.assertEqual(persisted, result["trace"])
        transitions = [e["transition"] for e in persisted if e["event"] == "transition"]
        self.assertTrue(transitions)
        for row in transitions:
            self.assertEqual(row["schema_version"], "p2-transition-0.1")
            self.assertGreaterEqual(row["duration_wall_s"], 0)
            self.assertIsNotNone(row["observation_before"])
            self.assertIsNotNone(row["observation_after"])
            self.assertNotIn("_scenario", json.dumps(row))
            self.assertNotIn("recoverable", json.dumps(row))

    def test_journal_error_prevents_dispatch_and_stop_error_is_not_success(self):
        class BrokenJournal:
            def write(self, value):
                raise OSError("secret")
        env = ScriptEnvironment()
        result = run_baseline(parse_task("前往A"), env, config=FAST, journal=BrokenJournal())
        self.assertEqual(result["reason"], "JOURNAL_ERROR")
        self.assertEqual(env.actions, {})
        class BrokenStop(ScriptEnvironment):
            def stop_vehicle(self, *args):
                raise OSError("secret")
        result = run_baseline(parse_task("前往A"), BrokenStop(), config=FAST)
        self.assertEqual(result["reason"], "STOP_UNVERIFIED")
        self.assertNotIn("secret", str(result))

    def test_cli_exports_baseline_and_transitions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = subprocess.run([sys.executable, "-m", "feedback_agent", "--task", "前往A然后B",
                                     "--calls", "2", "--poll-interval", ".001",
                                     "--journal", str(root/"trace.jsonl"),
                                     "--transitions", str(root/"data.jsonl"),
                                     "--output", str(root/"result.json")],
                                    capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)
            report = json.loads((root/"result.json").read_text(encoding="utf-8"))
            self.assertEqual(report["state"], "completed")
            self.assertEqual(report["runtime_id"], "m0-rule-baseline")
            rows = (root/"data.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(rows), sum(e["event"] == "transition" for e in report["trace"]))


class TemporalEvidenceTests(unittest.TestCase):
    def test_dynamic_samples_are_not_conflicts_but_same_sample_is(self):
        store = EvidenceStore("ep", max_records=4)
        store.add("vehicle_state", {"x": 0}, "o1", 0, "ep")
        store.add("vehicle_state", {"x": 1}, "o2", 1, "ep")
        self.assertEqual([r["validity"] for r in store.context(1)], ["valid", "valid"])
        store.add("vehicle_state", {"x": 2}, "o2", 1, "ep")
        self.assertEqual([r["validity"] for r in store.context(1)], ["valid", "conflict", "conflict"])

    def test_history_is_bounded_and_values_are_snapshots(self):
        store = EvidenceStore("ep", max_records=3)
        value = {"x": 0}
        store.add("vehicle_state", value, "o0", 0, "ep")
        value["x"] = 99
        self.assertEqual(store.records[0]["value"]["x"], 0)
        for i in range(10):
            store.add("vehicle_state", {"x": i}, str(i), i, "ep")
        self.assertEqual(len(store.records), 3)
        view = store.context(9)
        view[0]["value"]["x"] = -1
        self.assertNotEqual(store.records[0]["value"]["x"], -1)
