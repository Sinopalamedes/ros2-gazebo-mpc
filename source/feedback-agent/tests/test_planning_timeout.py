import threading
import time
import unittest

from feedback_agent.decision.baseline import run_baseline,SupervisorConfig
from feedback_agent.core import parse_task
from feedback_agent.execution.script import ScriptEnvironment


class PlanningTimeoutTests(unittest.TestCase):
    def test_planning_can_exceed_io_deadline_without_changing_io_budget(self):
        env=ScriptEnvironment()
        def prepare(*_):
            time.sleep(.06)
            return dict(status='found',poses=[])
        config=SupervisorConfig(io_timeout_s=.03,planning_timeout_s=.3,cleanup_timeout_s=.2)
        result=run_baseline(parse_task('前往A'),env,config=config,prepare_reference=prepare)
        self.assertEqual(result['state'],'completed',result['reason'])
        self.assertEqual(config.io_timeout_s,.03)

    def test_planning_deadline_failure_is_explicit_and_never_dispatches(self):
        env=ScriptEnvironment()
        def prepare(*_):
            time.sleep(.08)
            return dict(status='found')
        result=run_baseline(parse_task('前往A'),env,
            config=SupervisorConfig(io_timeout_s=.2,planning_timeout_s=.02,cleanup_timeout_s=.2),prepare_reference=prepare)
        self.assertEqual(result['reason'],'PLANNING_TIMEOUT')
        self.assertEqual(env.actions,{})
        self.assertTrue(result['stop_verified'])

    def test_cancel_interrupts_longer_planning_wait_before_any_motion(self):
        cancel=threading.Event();env=ScriptEnvironment()
        def prepare(*_):
            cancel.set();time.sleep(.06)
            return dict(status='found')
        result=run_baseline(parse_task('前往A'),env,cancelled=cancel.is_set,
            config=SupervisorConfig(io_timeout_s=.2,planning_timeout_s=.3,cleanup_timeout_s=.2),prepare_reference=prepare)
        self.assertEqual(result['state'],'cancelled')
        self.assertEqual(env.actions,{})
        self.assertTrue(result['stop_verified'])

    def test_invalid_planning_deadline_rejected_and_default_compatible(self):
        self.assertIsNone(SupervisorConfig().planning_timeout_s)
        for value in (True,0,-1,float('inf'),31):
            with self.assertRaisesRegex(ValueError,'INVALID_SUPERVISOR_CONFIG'):
                SupervisorConfig(planning_timeout_s=value)


if __name__=='__main__':unittest.main()
