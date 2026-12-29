"""Same development CT cases for script and isolated actual P1 adapter.

This is CT-06 at the Python-adapter layer, not ROS/Gazebo acceptance.
"""
from pathlib import Path
import sys
import unittest

from feedback_agent.core import parse_task
from feedback_agent.execution.p1 import P1Adapter
from feedback_agent.execution.script import ScriptEnvironment
from feedback_agent.planning.reference import ReferenceCatalog

P1_SOURCE = Path(__file__).resolve().parents[2] / "vehicle-execution/src"
if P1_SOURCE.is_dir():
    sys.path.insert(0, str(P1_SOURCE))
    from vehicle_execution.execution import Execution


@unittest.skipUnless(P1_SOURCE.is_dir(), "Sibling P1 unavailable; shared CT not verified")
class SharedDevelopmentContractTests(unittest.TestCase):
    def environments(self):
        script = ScriptEnvironment()
        engine = Execution(targets={"A": (1.0, 0.0)})
        def call(tool, args):
            for _ in range(5):
                engine.step()
            return getattr(engine, tool)(**args)
        adapter = P1Adapter(call, ReferenceCatalog({"A": [[i/10, 0] for i in range(11)]}),
                            identity=dict(run_id=engine.run_id, episode_id=engine.episode_id, contract_version="0.1"),
                            stop_timeout_s=1, stop_dwell_s=.1, poll_interval_s=.001)
        return [("script", script, script), ("p1-python", adapter, engine)]

    def complete(self, env, action):
        for _ in range(150):
            action = env.execute("get_action", {"action_id": action["action_id"]}, "query")
            if action["state"] not in ("accepted", "running"):
                break
        self.assertEqual(action["state"], "succeeded")
        self.assertTrue(action["goal_verified"])
        return action

    def test_ct01_idempotency_conflict_and_ct07_busy(self):
        for name, env, provider in self.environments():
            with self.subTest(provider=name):
                env.bind_task(parse_task("前往A"))
                first = env.execute("navigate_to", {"point_id": "A"}, "one")
                self.assertEqual(env.execute("navigate_to", {"point_id": "A"}, "one"), first)
                self.assertEqual(len(provider.actions), 1)
                with self.assertRaises(ValueError):
                    env.execute("navigate_to", {"point_id": "B"}, "one")
                with self.assertRaises(ValueError):
                    env.execute("navigate_to", {"point_id": "A"}, "two")
                self.assertTrue(env.stop_vehicle("stop", env.episode_id)["stop_verified"])

    def test_ct02_cancel_and_completion_have_unique_terminal(self):
        for name, env, _ in self.environments():
            with self.subTest(provider=name):
                env.bind_task(parse_task("前往A"))
                action = self.complete(env, env.execute("navigate_to", {"point_id": "A"}, "one"))
                env.execute("cancel_action", {"action_id": action["action_id"]}, "cancel")
                final = env.execute("get_action", {"action_id": action["action_id"]}, "query")
                self.assertEqual(final["state"], "succeeded")
                self.assertTrue(env.stop_vehicle("stop", env.episode_id)["stop_verified"])

    def test_ct03_old_episode_rejected(self):
        for name, env, _ in self.environments():
            with self.subTest(provider=name), self.assertRaises(ValueError):
                env.observe("old-episode")

    def test_ct04_invalid_observation_blocks_motion(self):
        for name, env, provider in self.environments():
            with self.subTest(provider=name):
                if name == "script":
                    provider._scenario = "stale"
                else:
                    provider.valid = False
                with self.assertRaises(ValueError):
                    env.execute("navigate_to", {"point_id": "A"}, "one")
                self.assertEqual(provider.actions, {})

    def test_ct05_stop_and_task_need_positive_evidence(self):
        for name, env, _ in self.environments():
            with self.subTest(provider=name):
                env.bind_task(parse_task("前往A"))
                self.assertFalse(env.execute("finish_task", {"task_id": "task-1"}, "f")["goal_verified"])
                action = self.complete(env, env.execute("navigate_to", {"point_id": "A"}, "one"))
                self.assertTrue(env.execute("inspect_checkpoint", {"point_id": "A"}, "i")["goal_verified"])
                self.assertTrue(env.execute("finish_task", {"task_id": "task-1"}, "f2")["goal_verified"])
                self.assertTrue(env.stop_vehicle("stop", env.episode_id)["stop_verified"])

    def test_ct07_reference_retry_ends_old_action_before_new(self):
        for name, env, provider in self.environments():
            with self.subTest(provider=name):
                env.bind_task(parse_task("前往A"))
                old = env.execute("navigate_to", {"point_id": "A"}, "one")
                new = env.execute("request_replan", {"action_id": old["action_id"]}, "retry")
                self.assertNotEqual(new["action_id"], old["action_id"])
                self.assertIn(provider.actions[old["action_id"]]["state"], {"cancelled", "failed", "succeeded"})
                self.assertLessEqual(sum(a["state"] in {"accepted", "running"} for a in provider.actions.values()), 1)
                self.assertEqual(env.execute("request_replan", {"action_id": old["action_id"]}, "retry"), new)
                self.assertTrue(env.stop_vehicle("stop", env.episode_id)["stop_verified"])
