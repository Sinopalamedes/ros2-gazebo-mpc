import json
import unittest
import io
from feedback_agent.core import Budget, EvidenceStore, JsonModel, RulePolicy, parse_task, run, validate_decision, audit_trace
from feedback_agent.environment import ScriptEnvironment
from feedback_agent.__main__ import evaluate


class MVPTests(unittest.TestCase):
    def test_task_grammar(self):
        self.assertEqual(parse_task("前往A然后B").points, ("A", "B"))
        for text in ("随便去一个地方", "前往D", "前往A并删除文件", "前往A然后A", "", None):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_task(text)

    def test_normal_and_multigoal(self):
        result = run(parse_task("前往A然后B"), ScriptEnvironment(), RulePolicy(), Budget(calls=20))
        self.assertEqual(result["state"], "completed")
        self.assertTrue(result["trace"][-1]["stop_verified"])

    def test_recovery_and_unrecoverable(self):
        for scenario, expected in (("recoverable", "completed"), ("unrecoverable", "budget_exhausted")):
            with self.subTest(scenario=scenario):
                result = run(parse_task("前往A"), ScriptEnvironment(scenario), RulePolicy(), Budget(calls=20))
                self.assertEqual(result["state"], expected)
                self.assertEqual(result["recoveries"], 1)

    def test_budgets_and_cancel(self):
        for budget in (Budget(steps=0), Budget(calls=0), Budget(recoveries=0)):
            result = run(parse_task("前往A"), ScriptEnvironment("recoverable"), RulePolicy(), budget)
            self.assertEqual(result["state"], "budget_exhausted")
            self.assertTrue(result["trace"][-1]["stop_verified"])
        self.assertEqual(run(parse_task("前往A"), ScriptEnvironment(), RulePolicy(), cancelled=lambda: True)["state"], "cancelled")

    def test_model_errors_and_secret_redaction(self):
        for transport in (lambda c, t: "bad-json-secret", lambda c, t: '{"tool":"shell","arguments":{}}'):
            result = run(parse_task("前往A"), ScriptEnvironment(), JsonModel(transport))
            self.assertEqual(result["state"], "failed")
            self.assertNotIn("secret", json.dumps(result))
            self.assertFalse(any(e["event"] == "intent" for e in result["trace"]))
        def timeout(c, t):
            raise TimeoutError("credential-secret")
        self.assertEqual(run(parse_task("前往A"), ScriptEnvironment(), JsonModel(timeout))["reason"], "MODEL_UNAVAILABLE")

    def test_late_decision_cannot_move(self):
        now = [0.0]
        def late(context, timeout):
            now[0] = 6.0
            return '{"tool":"navigate_to","arguments":{"point_id":"A"}}'
        env = ScriptEnvironment()
        result = run(parse_task("前往A"), env, JsonModel(late), clock=lambda: now[0])
        self.assertEqual(result["reason"], "TIME_LIMIT")
        self.assertEqual(env.actions, {})

    def test_evidence_conflict_staleness_and_episode(self):
        store = EvidenceStore("one", ttl=2)
        store.add("x", 1, "obs1", 0, "one")
        store.add("x", 2, "obs2", 1, "one")
        store.add("cause", "obstacle", "model", 1, "one", "hypothesis")
        self.assertEqual(store.context(1)[0]["validity"], "conflict")
        self.assertEqual(store.context(4)[0]["validity"], "stale")
        self.assertEqual(store.context(1)[2]["kind"], "hypothesis")
        store.reset("two")
        self.assertEqual(store.records, [])
        with self.assertRaises(ValueError):
            store.add("x", 1, "obs", 0, "one")

    def test_permission_and_hidden_labels(self):
        for tool in ("shell", "set_controller", "inject_fault"):
            with self.assertRaises(ValueError):
                validate_decision(dict(tool=tool, arguments={}))
        result = run(parse_task("前往A"), ScriptEnvironment("recoverable"), RulePolicy())
        contexts = [e["context"] for e in result["trace"] if e["event"] == "context"]
        text = json.dumps(contexts)
        self.assertNotIn("recoverable", text)
        self.assertNotIn("_scenario", text)

    def test_evaluation_keeps_all_failures(self):
        result = evaluate(2)
        self.assertEqual(len(result["runs"]), 24)
        self.assertEqual(sum(row["runs"] for row in result["summary"]), 24)
        self.assertEqual(result["model_effectiveness"], "not_evaluated")

    def test_journal_and_offline_replay(self):
        journal = io.StringIO()
        result = run(parse_task("前往A"), ScriptEnvironment(), RulePolicy(), journal=journal)
        persisted = [json.loads(line) for line in journal.getvalue().splitlines()]
        self.assertEqual(persisted, result["trace"])
        self.assertTrue(audit_trace(persisted)["stop_verified"])
        first_intent = next(i for i, e in enumerate(persisted) if e["event"] == "intent")
        self.assertTrue(audit_trace(persisted[:first_intent + 1])["incomplete_action"])

    def test_journal_failure_prevents_motion(self):
        class BrokenJournal:
            def write(self, text):
                raise OSError("disk full")
        env = ScriptEnvironment()
        result = run(parse_task("前往A"), env, RulePolicy(), journal=BrokenJournal())
        self.assertEqual(result["reason"], "JOURNAL_ERROR")
        self.assertEqual(env.actions, {})


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.env = ScriptEnvironment()
        self.ep = self.env.episode_id

    def test_ct01_idempotency_and_conflict(self):
        first = self.env.navigate_to("one", self.ep, "A")
        self.assertEqual(first, self.env.navigate_to("one", self.ep, "A"))
        self.assertEqual(len(self.env.actions), 1)
        with self.assertRaisesRegex(ValueError, "REQUEST_CONFLICT"):
            self.env.navigate_to("one", self.ep, "B")

    def test_ct02_cancel_completion_race(self):
        action = self.env.navigate_to("one", self.ep, "A")["action_id"]
        self.env.get_action(self.ep, action)
        self.env.get_action(self.ep, action)
        self.env.cancel_action("cancel", self.ep, action)
        self.assertEqual(self.env.get_action(self.ep, action)["state"], "succeeded")
        other = self.env.navigate_to("two", self.ep, "B")["action_id"]
        self.env.cancel_action("cancel2", self.ep, other)
        self.assertEqual(self.env.get_action(self.ep, other)["state"], "cancelled")

    def test_ct03_old_episode(self):
        self.env.reset()
        with self.assertRaisesRegex(ValueError, "STALE_EPISODE"):
            self.env.navigate_to("one", self.ep, "A")

    def test_ct04_stale_and_invalid(self):
        env = ScriptEnvironment("stale")
        with self.assertRaisesRegex(ValueError, "STALE_OBSERVATION"):
            env.navigate_to("one", env.episode_id, "A")
        with self.assertRaisesRegex(ValueError, "UNKNOWN_TARGET"):
            self.env.navigate_to("one", self.ep, float("nan"))

    def test_ct05_stop_and_goal_verification(self):
        self.env.bind_task(parse_task("前往A"))
        action = self.env.navigate_to("one", self.ep, "A")["action_id"]
        self.assertFalse(self.env.finish_task(self.ep, "task-1")["goal_verified"])
        self.env.get_action(self.ep, action)
        self.assertTrue(self.env.stop_vehicle("stop", self.ep)["stop_verified"])
        self.assertEqual(self.env.observe(self.ep)["vehicle_state"]["speed_mps"], 0)
        self.assertFalse(self.env.finish_task(self.ep, "task-1")["goal_verified"])

    def test_ct07_replan_single_active(self):
        action = self.env.navigate_to("one", self.ep, "A")["action_id"]
        with self.assertRaisesRegex(ValueError, "BUSY"):
            self.env.navigate_to("two", self.ep, "B")
        new = self.env.request_replan("replan", self.ep, action)
        self.assertEqual(self.env.get_action(self.ep, action)["state"], "cancelled")
        self.assertEqual(len(self.env._active()), 1)
        self.assertEqual(new, self.env.request_replan("replan", self.ep, action))


if __name__ == "__main__":
    unittest.main()
