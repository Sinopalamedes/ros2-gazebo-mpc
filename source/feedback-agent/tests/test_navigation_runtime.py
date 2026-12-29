import threading
import unittest
from unittest.mock import patch

from feedback_agent.core import parse_task
from feedback_agent.decision.baseline import run_baseline, SupervisorConfig
from feedback_agent.demo.navigation import PlannedReferences
from feedback_agent.execution.script import ScriptEnvironment


class NavigationRuntimeTests(unittest.TestCase):
    def test_plan_each_goal_only_after_previous_verification(self):
        env = ScriptEnvironment()
        seen = []
        def prepare(point, observation):
            seen.append((point, observation['observation_id']))
            return dict(status='found')
        result = run_baseline(parse_task('前往A然后B'), env, prepare_reference=prepare)
        self.assertEqual(result['state'], 'completed')
        self.assertEqual([p for p, _ in seen], ['A', 'B'])
        events = result['trace']
        verified = next(i for i,e in enumerate(events) if e['event']=='step_verified')
        second = next(i for i,e in enumerate(events) if e['event']=='path_plan' and e['point_id']=='B')
        self.assertLess(verified, second)
        self.assertEqual(sum(e['event']=='passive_decision' for e in events), 2)

    def test_no_plan_never_sends_motion(self):
        result = run_baseline(parse_task('前往A'), ScriptEnvironment(),
                              prepare_reference=lambda *_: dict(status='not_found'))
        self.assertEqual(result['reason'], 'PATH_NOT_FOUND')
        self.assertTrue(result['stop_verified'])
        self.assertFalse(any(e['event']=='intent' for e in result['trace']))

    def test_cancel_during_planning_discards_late_result(self):
        entered, release, cancelled, finished = [threading.Event() for _ in range(4)]
        def prepare(*_):
            entered.set()
            release.wait(2)
            finished.set()
            return dict(status='found')
        output = []
        thread = threading.Thread(target=lambda: output.append(run_baseline(
            parse_task('前往A然后B'), ScriptEnvironment(), prepare_reference=prepare,
            cancelled=cancelled.is_set)))
        thread.start()
        try:
            self.assertTrue(entered.wait(1))
            cancelled.set();thread.join(2)
            self.assertFalse(thread.is_alive())
            self.assertEqual(output[0]['state'], 'cancelled')
            release.set();self.assertTrue(finished.wait(1))
            self.assertFalse(any(e['event']=='intent' for e in output[0]['trace']))
        finally:
            release.set();thread.join(3)

    def test_failure_stops_task_without_next_goal_or_retry(self):
        result = run_baseline(parse_task('前往A然后B'), ScriptEnvironment('unrecoverable'), recovery=False)
        decisions = [e for e in result['trace'] if e['event']=='passive_decision']
        self.assertEqual(decisions[-1]['decision'], 'STOP_TASK')
        motion = [e for e in result['trace'] if e['event']=='intent' and e['tool'] in ('navigate_to','request_replan')]
        self.assertEqual(len(motion), 1)
        self.assertTrue(result['stop_verified'])

    def test_provider_terminal_events_never_start_next_goal(self):
        for terminal in ('cancelled', 'timed_out', 'interrupted'):
            class TerminalEnvironment(ScriptEnvironment):
                def get_action(self, *args, **kwargs):
                    result = super().get_action(*args, **kwargs)
                    self.actions[result['action_id']].update(state=terminal, goal_verified=False)
                    self.speed = 0
                    return dict(result, state=terminal, goal_verified=False)
            with self.subTest(terminal=terminal):
                result = run_baseline(parse_task('前往A然后B'), TerminalEnvironment(), recovery=False)
                self.assertEqual(result['reason'], 'ACTION_' + terminal.upper())
                self.assertEqual(result['verified'], [])
                self.assertTrue(result['stop_verified'])
                self.assertTrue(any(e['event']=='passive_decision' and e['decision']=='STOP_TASK' for e in result['trace']))

    def test_zero_speed_running_is_not_a_failure_event(self):
        class StationaryFirst(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                value = super().get_action(*args, **kwargs)
                self.speed = 0
                return value
        result = run_baseline(parse_task('前往A'), StationaryFirst(), recovery=False)
        self.assertEqual(result['state'], 'completed')
        self.assertFalse(any(e['event']=='passive_decision' and e['decision']=='STOP_TASK' for e in result['trace']))

    def test_planner_uses_observation_pose_and_installs_only_validated_plan(self):
        env = ScriptEnvironment()
        observation = env.observe(env.episode_id)
        observation['frame_id'] = 'world'
        observation['vehicle_state'].update(x_m=1.5,y_m=.2,yaw_rad=.1)
        planner = PlannedReferences(env, {'A':[3.,.2]}, {}, {})
        with patch('feedback_agent.demo.navigation.search', return_value=dict(status='found', poses=[[1.5,.2,.1],[3.,.2,0]])) as search:
            plan = planner.prepare('A', observation)
        self.assertEqual(search.call_args.args[2], [1.5,.2,.1])
        self.assertEqual(plan['start_observation_id'], observation['observation_id'])
        self.assertIsNotNone(env.references)


if __name__ == '__main__':
    unittest.main()
