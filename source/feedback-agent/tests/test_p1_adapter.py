import unittest
from feedback_agent.core import parse_task, run, RulePolicy, Budget
from feedback_agent.execution.p1 import P1Adapter
from feedback_agent.execution.protocol import ExecutionError
from feedback_agent.execution.transport import HttpTransport
from feedback_agent.planning.reference import ReferenceCatalog


class ProviderDouble:
    """Actual P1 field names; controlled clocks and deliberately sparse replies."""
    def __init__(self):
        self.episode = "ep1"
        self.calls = []
        self.state = "accepted"
        self.speed = 0
        self.sim_time = 0
        self.advance_time = True
        self.validity = "valid"

    def health(self):
        return dict(run_id="run1", episode_id=self.episode, contract_version="0.1")

    def __call__(self, tool, arguments):
        self.calls.append((tool, arguments))
        if tool == "observe":
            self.sim_time += .1 if self.advance_time else 0
            return dict(**self.health(), observation_id=str(self.sim_time), sim_time_s=self.sim_time,
                        received_monotonic_s=-10000, frame_id="world", validity=self.validity,
                        vehicle_state=dict(x_m=0, y_m=0, yaw_rad=0, speed_mps=self.speed))
        if tool == "follow_path":
            return dict(action_id="one", state="accepted")
        if tool == "get_action":
            self.state = "succeeded"
            return dict(action_id="one", state=self.state, goal_verified=True, progress=1,
                        sim_time_s=self.sim_time, evidence_refs=["execution-one"], reason_code=None)
        if tool == "inspect_checkpoint":
            return dict(point_id=arguments["point_id"], result="verified")
        if tool == "stop_vehicle":
            return dict(state="stop_requested")
        if tool == "finish_task":
            raise AssertionError("P2 task must not map to a guessed P1 task")
        raise ValueError(tool)


def adapter(provider, **kwargs):
    return P1Adapter(provider, ReferenceCatalog({"A": [[0, 0], [.1, 0], [1, 0]]}),
                     stop_timeout_s=.05, poll_interval_s=.001, stop_dwell_s=.1, **kwargs)


class P1AdapterTests(unittest.TestCase):
    def test_stop_dwell_overlaps_terminal_wait_on_a_slow_simulation(self):
        from unittest.mock import patch
        wall = [0.0]

        class DelayedTerminal(ProviderDouble):
            def __call__(self, tool, arguments):
                if tool == 'observe':
                    wall[0] += .2
                result = super().__call__(tool, arguments)
                if tool == 'get_action':
                    result.update(state='cancelled' if self.sim_time >= .299 else 'running',
                                  goal_verified=False, reason_code='STOP_REQUESTED')
                return result

        provider = DelayedTerminal()
        instance = P1Adapter(provider, ReferenceCatalog({'A': [[0, 0], [1, 0]]}),
                             stop_timeout_s=.8, poll_interval_s=.001, stop_dwell_s=.3)
        instance.execute('navigate_to', {'point_id': 'A'}, request_id='start')
        observations_before_stop = sum(name == 'observe' for name, _ in provider.calls)
        with patch('feedback_agent.execution.p1.time.monotonic', side_effect=lambda: wall[0]), \
             patch('feedback_agent.execution.p1.time.sleep'):
            result = instance.stop_vehicle('stop', instance.episode_id)
        self.assertTrue(result['stop_verified'])
        self.assertEqual(sum(name == 'observe' for name, _ in provider.calls) - observations_before_stop, 4)

    def test_quiet_samples_without_terminal_action_cannot_verify_stop(self):
        from unittest.mock import patch
        wall = [0.0]

        class StillRunning(ProviderDouble):
            def __call__(self, tool, arguments):
                if tool == 'observe':
                    wall[0] += .2
                result = super().__call__(tool, arguments)
                if tool == 'get_action':
                    result.update(state='running', goal_verified=False)
                return result

        provider = StillRunning()
        instance = P1Adapter(provider, ReferenceCatalog({'A': [[0, 0], [1, 0]]}),
                             stop_timeout_s=.8, poll_interval_s=.001, stop_dwell_s=.3)
        instance.execute('navigate_to', {'point_id': 'A'}, request_id='start')
        with patch('feedback_agent.execution.p1.time.monotonic', side_effect=lambda: wall[0]), \
             patch('feedback_agent.execution.p1.time.sleep'):
            self.assertFalse(instance.stop_vehicle('stop', instance.episode_id)['stop_verified'])

    def test_explicit_speed_cap_forwarded_and_default_omitted(self):
        for speed in (None,.5):
            provider=ProviderDouble();instance=adapter(provider,desired_speed_mps=speed)
            instance.execute('navigate_to',dict(point_id='A'),request_id='speed')
            sent=provider.calls[-1][1]
            if speed is None:self.assertNotIn('desired_speed_mps',sent)
            else:self.assertEqual(sent['desired_speed_mps'],.5)
        with self.assertRaisesRegex(ValueError,'INVALID_DESIRED_SPEED'):
            adapter(ProviderDouble(),desired_speed_mps=0)

    def test_dynamic_goal_requires_bound_task_and_checked_reference(self):
        from feedback_agent.domain.actions import validate_decision
        from feedback_agent.domain.tasks import Task
        provider=ProviderDouble()
        goal='nav-approved'
        reference=ReferenceCatalog({goal:[[0,0],[.1,0],[1,0]]})
        instance=P1Adapter(provider,reference,poll_interval_s=.001)
        with self.assertRaisesRegex(ValueError,'UNKNOWN_TARGET'):
            validate_decision(dict(tool='navigate_to',arguments=dict(point_id=goal)))
        instance.bind_task(Task('navigation',(goal,)))
        instance.execute('navigate_to',dict(point_id=goal),request_id='approved')
        self.assertEqual(provider.calls[-1][0],'follow_path')
        self.assertEqual(provider.calls[-1][1]['point_id'],goal)
        with self.assertRaisesRegex(ValueError,'UNKNOWN_TARGET'):
            instance.execute('navigate_to',dict(point_id='not-bound'),request_id='rejected')

    def test_runtime_normalizes_real_response_shapes(self):
        provider = ProviderDouble()
        result = run(parse_task("前往A"), adapter(provider), RulePolicy())
        self.assertEqual(result["state"], "completed")
        self.assertTrue(result["trace"][-1]["stop_verified"])
        self.assertEqual(sum(tool == "follow_path" for tool, _ in provider.calls), 1)
        self.assertFalse(any(tool == "finish_task" for tool, _ in provider.calls))

    def test_ct01_same_request_and_content_conflict(self):
        provider = ProviderDouble()
        env = adapter(provider)
        args = {"point_id": "A"}
        one = env.execute("navigate_to", args, "r1")
        self.assertEqual(env.execute("navigate_to", args, "r1"), one)
        self.assertEqual(sum(tool == "follow_path" for tool, _ in provider.calls), 1)
        with self.assertRaisesRegex(ExecutionError, "REQUEST_CONFLICT"):
            env.execute("navigate_to", {"point_id": "B"}, "r1")

    def test_ct03_reset_does_not_retarget_new_episode(self):
        provider = ProviderDouble()
        env = adapter(provider)
        provider.episode = "ep2"
        with self.assertRaisesRegex(ExecutionError, "STALE_EPISODE"):
            env.execute("navigate_to", {"point_id": "A"}, "r1")
        self.assertFalse(any(tool == "follow_path" for tool, _ in provider.calls))

    def test_ct04_stale_observation_prevents_submit(self):
        provider = ProviderDouble()
        provider.validity = "invalid"
        env = adapter(provider)
        with self.assertRaisesRegex(ExecutionError, "STALE_OBSERVATION"):
            env.execute("navigate_to", {"point_id": "A"}, "r1")

    def test_ct05_stop_acknowledgement_not_verification(self):
        provider = ProviderDouble()
        provider.speed = .5
        env = adapter(provider)
        self.assertFalse(env.stop_vehicle("stop", env.episode_id)["stop_verified"])
        provider.speed = 0
        # A real changed measurement needs a new sample before freezing its clock.
        env.observe(env.episode_id)
        provider.advance_time = False
        self.assertFalse(env.stop_vehicle("stop2", env.episode_id)["stop_verified"])
        provider.advance_time = True
        self.assertTrue(env.stop_vehicle("stop3", env.episode_id)["stop_verified"])

    def test_checkpoint_requires_successful_action_evidence(self):
        env = adapter(ProviderDouble())
        self.assertFalse(env.execute("inspect_checkpoint", {"point_id": "A"}, "r1")["goal_verified"])
        self.assertFalse(env.execute("finish_task", {"task_id": "task-1"}, "r2")["goal_verified"])

    def test_stop_error_never_means_success(self):
        provider = ProviderDouble()
        original = provider.__class__.__call__
        class BrokenStop(ProviderDouble):
            def __call__(self, tool, args):
                if tool == "stop_vehicle":
                    raise TimeoutError("sensitive provider detail")
                return original(self, tool, args)
        result = run(parse_task("前往A"), adapter(BrokenStop()), RulePolicy())
        self.assertEqual(result["reason"], "STOP_UNVERIFIED")
        self.assertNotIn("sensitive", str(result))

    def test_transport_only_loopback_no_credentials_or_redirect_targets(self):
        for url in ("https://example.com", "http://example.com", "http://key:secret@localhost:8080", "http://localhost/path"):
            with self.subTest(url=url), self.assertRaises(ValueError):
                HttpTransport(url)
