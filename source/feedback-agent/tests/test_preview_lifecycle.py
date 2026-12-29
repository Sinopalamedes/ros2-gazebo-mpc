from copy import deepcopy
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from feedback_agent.demo.runtime import Runtime


class PreviewLifecycleTests(unittest.TestCase):
    def test_planning_and_failure_hide_old_preview_but_preserve_task(self):
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True);entered=threading.Event();release=threading.Event()
            old=dict(task_id='old',state='completed',trajectory=[[1,0]],reference=[[0,0],[1,0]])
            r.display=deepcopy(old);r.navigation=dict(plan_id='old-plan')
            def fail(args):
                entered.set();release.wait(3);raise ValueError('EXPECTED_PLANNING_FAILURE')
            r.plan_navigation=fail
            try:
                r.command('navigation_plan',dict(scope='karlsruhe'))
                self.assertTrue(entered.wait(1))
                s=r.snapshot()
                self.assertIsNone(s['navigation'])
                self.assertEqual(s['tracking']['mode'],'planning')
                self.assertEqual(s['tracking']['actual_path'],[])
                self.assertEqual(s['task']['task_id'],'old')
                release.set()
                deadline=time.monotonic()+3
                while r.busy and time.monotonic()<deadline:time.sleep(.01)
                s=r.snapshot()
                self.assertEqual(s['navigation_state'],'failed')
                self.assertEqual(s['tracking']['mode'],'failed')
                self.assertIsNone(s['navigation'])
            finally:
                release.set()
                deadline=time.monotonic()+3
                while r.busy and time.monotonic()<deadline:time.sleep(.01)
                r.close()

    def test_new_preview_completion_exits_history_selected_during_planning(self):
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True)
            # Exercise the real offline planner; no provider or motion commands.
            r.selected=dict(task_id='history',trajectory=[[99,99]],reference=[])
            example=r.navigation_examples['karlsruhe']
            try:
                r.plan_navigation(dict(scope='karlsruhe',start=example['start'],goal=example['goal'],selection={}))
                self.assertIsNone(r.selected)
                s=r.snapshot()
                self.assertEqual(s['navigation_state'],'ready')
                self.assertEqual(s['tracking']['mode'],'preview')
                self.assertEqual(s['tracking']['actual_path'],[])
            finally:r.close()


if __name__=='__main__':unittest.main()
