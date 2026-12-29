import json
import math
import tempfile
import unittest
from pathlib import Path

from vehicle_execution.control import Config, State, advance
from route_fixtures import plan
from vehicle_execution.execution import Execution, TERMINAL
from route_fixtures import make_routes


class ExecutionTests(unittest.TestCase):
    def test_controller_disconnect_stops_and_reports_failure(self):
        engine = Execution(routes=make_routes())
        action = engine.navigate_to('controller-test', engine.episode_id, 'A')
        def disconnected(*args):
            raise ValueError('MPC_TIMEOUT')
        engine.controller = disconnected
        row = engine.step()
        self.assertEqual(row['diagnostic']['controller_error'], 'MPC_TIMEOUT')
        self.assertLess(row['control']['acceleration_mps2'], 0)
        for _ in range(10):
            engine.step()
        status = engine.get_action(engine.episode_id, action['action_id'])
        self.assertEqual(status['reason_code'], 'SOLVER_FAILED')
        self.assertFalse(status['goal_verified'])

    def run_action(self, engine, steps=1000):
        rows = []
        for _ in range(steps):
            rows.append(engine.step())
            if not engine.active:
                break
        return rows

    def test_straight_and_curved_goals(self):
        for target in ("A", "B", "C"):
            with self.subTest(target=target):
                engine = Execution(routes=make_routes())
                result = engine.navigate_to("r", engine.episode_id, target)
                rows = self.run_action(engine)
                status = engine.get_action(engine.episode_id, result["action_id"])
                self.assertEqual(status["state"], "succeeded", status)
                self.assertTrue(status["goal_verified"])
                self.assertLessEqual(engine.state.speed_mps, engine.config.stop_speed)
                previous = 0
                for row in rows:
                    steer = row["control"]["steer_rad"]
                    self.assertLessEqual(abs(steer), engine.config.max_steer + 1e-9)
                    self.assertLessEqual(abs(steer-previous), engine.config.steer_rate*engine.config.dt + 1e-9)
                    previous = steer

    def test_infeasible_and_nonfinite(self):
        with self.assertRaisesRegex(ValueError, "NO_PATH"):
            plan(State(), (0, 1), Config())
        with self.assertRaises(ValueError):
            Execution({"bad": (math.nan, 0)})
        with self.assertRaises(ValueError):
            Config(dt=0)

    def test_idempotency_busy_conflict_and_episode(self):
        e = Execution(routes=make_routes())
        result = e.navigate_to("r", e.episode_id, "A")
        self.assertEqual(e.navigate_to("r", e.episode_id, "A"), result)
        with self.assertRaisesRegex(ValueError, "REQUEST_CONFLICT"):
            e.navigate_to("r", e.episode_id, "B")
        with self.assertRaisesRegex(ValueError, "BUSY"):
            e.navigate_to("other", e.episode_id, "B")
        with self.assertRaises(ValueError):
            e.observe("old")

    def test_cancel_needs_verified_stop_and_terminal_is_stable(self):
        e = Execution(routes=make_routes())
        action = e.navigate_to("r", e.episode_id, "A")["action_id"]
        for _ in range(15):
            e.step()
        self.assertGreater(e.state.speed_mps, e.config.stop_speed)
        self.assertEqual(e.cancel_action("c", e.episode_id, action)["state"], "cancel_requested")
        self.assertNotIn(e.get_action(e.episode_id, action)["state"], TERMINAL)
        self.run_action(e)
        self.assertEqual(e.get_action(e.episode_id, action)["state"], "cancelled")
        self.assertLessEqual(e.state.speed_mps, e.config.stop_speed)
        for _ in range(5):
            e.step()
        self.assertEqual(e.get_action(e.episode_id, action)["state"], "cancelled")

    def test_faults_and_timeout(self):
        for fault, expected in (("blocked", "NO_PROGRESS"), ("no_progress", "NO_PROGRESS"), ("solver_failed", "SOLVER_FAILED"), (None, "EXECUTION_TIMEOUT")):
            with self.subTest(fault=fault):
                e = Execution(config=Config(timeout=1 if fault is None else 60), routes=make_routes())
                a = e.navigate_to("r", e.episode_id, "A")["action_id"]
                e.inject_fault(fault)
                self.run_action(e)
                self.assertEqual(e.get_action(e.episode_id, a)["reason_code"], expected)
                self.assertNotIn("fault", json.dumps(e.observe(e.episode_id)))

    def test_invalid_observation_never_claims_stop(self):
        e = Execution(routes=make_routes())
        a = e.navigate_to("r", e.episode_id, "A")["action_id"]
        e.inject_fault("invalid_observation")
        for _ in range(20):
            e.step()
        self.assertNotIn(e.get_action(e.episode_id, a)["state"], TERMINAL)
        with self.assertRaisesRegex(ValueError, "STALE_OBSERVATION"):
            e.navigate_to("next", e.episode_id, "B")
        e.inject_fault(None)
        self.run_action(e)
        self.assertEqual(e.get_action(e.episode_id, a)["reason_code"], "STALE_OBSERVATION")

    def test_save_and_reset(self):
        e = Execution(routes=make_routes())
        e.navigate_to("r", e.episode_id, "A")
        rows = self.run_action(e)
        with tempfile.TemporaryDirectory() as directory:
            saved = e.save(directory, rows)
            manifest = json.loads((saved / "manifest.json").read_text())
            self.assertEqual(manifest["run_id"], e.run_id)
            self.assertEqual(len((saved / "trajectory.jsonl").read_text().splitlines()), len(rows))
        old = e.episode_id
        e.reset()
        with self.assertRaises(ValueError):
            e.observe(old)

    def test_replan_stops_old_action_and_is_idempotent(self):
        e = Execution(routes=make_routes())
        old = e.navigate_to("r", e.episode_id, "A")["action_id"]
        for _ in range(10):
            e.step()
        new = e.request_replan("replan", e.episode_id, old)
        self.assertEqual(e.get_action(e.episode_id, old)["state"], "cancelled")
        self.assertNotEqual(new["action_id"], old)
        self.assertEqual(e.request_replan("replan", e.episode_id, old), new)
        self.assertEqual(e.active, new["action_id"])

    def test_finish_requires_evidence(self):
        e = Execution(routes=make_routes())
        self.assertFalse(e.finish_task(e.episode_id, "visit_A")["verified"])
        e.navigate_to("r", e.episode_id, "A")
        self.run_action(e)
        self.assertTrue(e.finish_task(e.episode_id, "visit_A")["verified"])
        self.assertFalse(e.finish_task(e.episode_id, "visit_all")["verified"])

    def test_external_measurement_does_not_use_prediction_as_truth(self):
        e = Execution(routes=make_routes())
        a = e.navigate_to("r", e.episode_id, "A")["action_id"]
        for i in range(100):
            e.step(State(), i * e.config.dt)
            if not e.active:
                break
        self.assertEqual(e.state.x_m, 0)
        self.assertEqual(e.get_action(e.episode_id, a)["reason_code"], "NO_PROGRESS")
        with self.assertRaises(ValueError):
            e.step(State(), 0)

    def test_query_does_not_refresh_stale_observation(self):
        e = Execution(routes=make_routes())
        original = e.received_monotonic_s
        e.received_monotonic_s -= 10
        first = e.observe(e.episode_id)
        second = e.observe(e.episode_id)
        self.assertEqual(first["received_monotonic_s"], second["received_monotonic_s"])
        self.assertLess(first["received_monotonic_s"], original)
        self.assertEqual(first["validity"], "invalid")
        with self.assertRaisesRegex(ValueError, "STALE_OBSERVATION"):
            e.navigate_to("stale", e.episode_id, "A")


if __name__ == "__main__":
    unittest.main()
