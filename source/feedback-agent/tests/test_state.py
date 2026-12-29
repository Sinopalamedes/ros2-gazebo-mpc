"""Independent telemetry and supervision; deterministic barriers for concurrency."""
from copy import deepcopy
import threading
import time
import unittest

from feedback_agent.demo.backend import P1Host, p1_available
from feedback_agent.state import ObservationMonitor, ObservationStore
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.domain.budget import Budget
from feedback_agent.domain.tasks import parse_task
from feedback_agent.execution.script import ScriptEnvironment


def observation(number=1):
    return dict(run_id="run", episode_id="episode", contract_version="0.1", frame_id="world",
                observation_id=f"obs-{number}", sim_time_s=float(number), validity="valid",
                vehicle_state=dict(x_m=float(number), y_m=0., yaw_rad=0., speed_mps=0.))


class StateStoreTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.store = ObservationStore("run", "episode", max_age_s=2, capacity=2, clock=lambda:self.now)

    def test_initial_unknown_and_missing_environment_are_explicit(self):
        snap = self.store.snapshot()
        self.assertFalse(snap["usable"])
        self.assertIsNone(snap["observation"])
        self.assertEqual(snap["environment"]["status"], "unknown")
        self.assertIsNone(snap["environment"]["obstacles"])

    def test_duplicate_cannot_renew_freshness(self):
        self.store.publish(observation())
        self.now += 3
        self.store.publish(observation())
        snap = self.store.snapshot()
        self.assertFalse(snap["usable"])
        self.assertEqual(snap["error_code"], "STALE_OBSERVATION")
        self.assertEqual(snap["revision"], 1)

    def test_copy_boundary_whitelist_and_bounded_history(self):
        value = observation()
        value["private_fault"] = "must-not-propagate"
        self.store.publish(value)
        value["vehicle_state"]["x_m"] = 999
        snap = self.store.snapshot()
        self.assertEqual(snap["observation"]["vehicle_state"]["x_m"], 1)
        self.assertNotIn("private_fault", str(snap))
        snap["observation"]["vehicle_state"]["x_m"] = 777
        self.assertEqual(self.store.snapshot()["observation"]["vehicle_state"]["x_m"], 1)
        for i in range(2,8):
            self.store.publish(observation(i))
        self.assertEqual(self.store.snapshot()["retained_samples"], 2)
        self.assertEqual(self.store.snapshot()["revision"], 7)

    def test_identity_conflict_and_time_rollback_latch_until_restart(self):
        for mutation in ("identity", "conflict", "time"):
            with self.subTest(mutation=mutation):
                store = ObservationStore("run", "episode")
                store.publish(observation())
                bad = observation(2)
                if mutation == "identity":
                    bad["episode_id"] = "other"
                elif mutation == "conflict":
                    bad["observation_id"] = "obs-1"
                else:
                    bad["sim_time_s"] = .5
                self.assertFalse(store.publish(bad))
                store.publish(observation(3))
                self.assertFalse(store.snapshot()["usable"])
                self.assertEqual(store.snapshot()["revision"], 1)

    def test_transient_failure_requires_a_new_valid_sample_to_recover(self):
        self.store.publish(observation())
        self.store.fail()
        self.store.publish(observation())
        self.assertFalse(self.store.snapshot()["usable"])
        self.store.publish(observation(2))
        self.assertTrue(self.store.snapshot()["usable"])

    def test_invalid_numbers_frames_and_validity_never_become_usable(self):
        for key,value in (("frame_id","map"),("validity","invalid"),("sim_time_s",float("nan"))):
            with self.subTest(key=key):
                sample = observation()
                sample[key] = value
                self.assertFalse(self.store.publish(sample))
                self.assertFalse(self.store.snapshot()["usable"])


class MonitorTests(unittest.TestCase):
    def test_collection_advances_while_other_worker_is_blocked(self):
        entered, release, sampled = threading.Event(), threading.Event(), threading.Event()
        number = 0
        def source():
            nonlocal number
            number += 1
            if number >= 3:
                sampled.set()
            return observation(number)
        def slow_policy():
            entered.set()
            release.wait(2)
        monitor = ObservationMonitor(source,"run","episode",interval_s=.01)
        policy = threading.Thread(target=slow_policy)
        try:
            policy.start()
            self.assertTrue(entered.wait(1))
            monitor.start()
            self.assertTrue(sampled.wait(1))
            self.assertTrue(policy.is_alive())
            self.assertGreaterEqual(monitor.snapshot()["revision"],2)
        finally:
            release.set()
            policy.join(1)
            self.assertTrue(monitor.close())

    def test_blocked_reader_close_is_bounded_and_late_sample_is_discarded(self):
        entered, release = threading.Event(), threading.Event()
        def source():
            entered.set()
            release.wait(2)
            return observation()
        monitor = ObservationMonitor(source,"run","episode",interval_s=.01)
        try:
            monitor.start()
            self.assertTrue(entered.wait(1))
            self.assertFalse(monitor.close(.02))
            self.assertTrue(monitor.snapshot()["collector"]["worker_alive"])
            self.assertFalse(monitor.snapshot()["collector"]["running"])
        finally:
            release.set()
            self.assertTrue(monitor.close(1))
        self.assertEqual(monitor.snapshot()["revision"],0)

    def test_errors_are_sanitized_and_configuration_is_bounded(self):
        def source():
            raise RuntimeError("private-path-or-token")
        monitor = ObservationMonitor(source,"run","episode")
        try:
            monitor.start()
            self.assertTrue(monitor.wait_initial(1))
            self.assertEqual(monitor.snapshot()["error_code"],"OBSERVATION_UNAVAILABLE")
            self.assertNotIn("private-path",str(monitor.snapshot()))
        finally:
            monitor.close()
        with self.assertRaises(ValueError):
            ObservationMonitor(source,"run","episode",interval_s=0)

    def test_adapter_identity_or_conflict_failure_cannot_be_cleared_by_later_samples(self):
        monitor=ObservationMonitor(lambda:observation(),"run","episode")
        monitor.store.publish(observation())
        monitor.store.fail("OBSERVATION_CONFLICT")
        monitor.store.publish(observation(2))
        self.assertFalse(monitor.snapshot()["usable"])
        self.assertEqual(monitor.snapshot()["error_code"],"OBSERVATION_CONFLICT")


class StateSupervisionTests(unittest.TestCase):
    def test_bad_state_prevents_motion_but_cleanup_still_runs(self):
        env = ScriptEnvironment()
        result = run_baseline(parse_task("前往A"),env,state_snapshot=lambda:dict(
            run_id=env.run_id,episode_id=env.episode_id,usable=False))
        self.assertEqual(result["primary_reason"],"STATE_UNAVAILABLE")
        self.assertFalse(env.actions)
        self.assertTrue(result["stop_verified"])

    def test_monitor_failure_interrupts_blocked_policy_without_dispatching_retry(self):
        env = ScriptEnvironment("recoverable")
        entered, release = threading.Event(), threading.Event()
        healthy = threading.Event()
        healthy.set()
        class Policy:
            def decide(self, context, timeout_s):
                self.context = deepcopy(context)
                entered.set()
                release.wait(2)
                return "RETRY_REFERENCE"
        policy = Policy()
        results = []
        worker = threading.Thread(target=lambda:results.append(run_baseline(
            parse_task("前往A"),env,Budget(seconds=3),recovery_policy=policy,
            config=SupervisorConfig(io_timeout_s=1),state_snapshot=lambda:dict(
                run_id=env.run_id,episode_id=env.episode_id,usable=healthy.is_set()))))
        try:
            worker.start()
            self.assertTrue(entered.wait(1))
            healthy.clear()
            worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(results[0]["primary_reason"],"STATE_UNAVAILABLE")
            self.assertTrue(results[0]["stop_verified"])
            self.assertIn("state_snapshot",policy.context)
            self.assertFalse(any(e["event"]=="intent" and e["tool"]=="request_replan" for e in results[0]["trace"]))
        finally:
            release.set()
            worker.join(2)


@unittest.skipUnless(p1_available(), "Sibling P1 mathematical source unavailable")
class P1ConcurrentStateTests(unittest.TestCase):
    def test_real_http_observations_continue_during_blocked_task_read(self):
        host = P1Host(speedup=10)
        entered, release, cancel = threading.Event(), threading.Event(), threading.Event()
        original = host.environment.execute
        results = []
        def execute(tool, arguments, request_id):
            if tool == "get_action":
                entered.set()
                release.wait(3)
            return original(tool, arguments, request_id)
        host.environment.execute = execute
        worker = threading.Thread(target=lambda:results.append(run_baseline(
            parse_task("前往A然后B"),host.environment,Budget(seconds=4),
            config=SupervisorConfig(io_timeout_s=2),cancelled=cancel.is_set,
            state_snapshot=host.state_snapshot)))
        try:
            worker.start()
            self.assertTrue(entered.wait(1))
            before = host.state_snapshot()["revision"]
            deadline = time.monotonic()+1
            while host.state_snapshot()["revision"] <= before and time.monotonic()<deadline:
                time.sleep(.01)
            self.assertGreater(host.state_snapshot()["revision"],before)
            self.assertTrue(worker.is_alive())
            cancel.set()
            worker.join(2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(results[0]["state"],"cancelled")
            self.assertTrue(results[0]["stop_verified"])
            self.assertEqual([e["arguments"]["point_id"] for e in results[0]["trace"]
                              if e["event"]=="intent" and e["tool"]=="navigate_to"],["A"])
        finally:
            release.set()
            cancel.set()
            worker.join(3)
            host.close()
        self.assertFalse(host.state_snapshot()["collector"]["worker_alive"])
