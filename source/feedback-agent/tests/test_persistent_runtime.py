import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from uuid import uuid4

from feedback_agent.demo.result_store import ResultStore
from feedback_agent.demo.runtime import Runtime


class PersistentRuntimeTests(unittest.TestCase):
    def test_results_survive_restart_and_report_is_offline(self):
        with TemporaryDirectory() as directory:
            store = ResultStore(directory); task = uuid4().hex
            view = dict(task_id=task, target='A', state='completed', reason='<script>bad</script>', saved_at='2026-10-28')
            store.save(view, {'gazebo': b'image'})
            reopened = ResultStore(directory)
            self.assertEqual(reopened.load(task), view)
            report = reopened.report(task)
            self.assertIn('data:image/jpeg;base64,', report)
            self.assertNotIn('<script>', report)
            self.assertNotIn('fetch(', report)
            self.assertEqual(len(reopened.list()), 1)
            with self.assertRaises(ValueError): reopened.save(view, {})
            with self.assertRaises(ValueError): reopened.load('../escape')

    def test_cancel_is_bound_to_current_task_and_new_does_not_erase_history(self):
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            try:
                runtime.busy = runtime.task_running = True; runtime.current_id = 'current'
                with self.assertRaises(ValueError): runtime.command('cancel', dict(task_id='old'))
                self.assertFalse(runtime.cancelled.is_set())
                runtime.command('cancel', dict(task_id='current'))
                self.assertTrue(runtime.cancelled.is_set())
                with self.assertRaises(ValueError): runtime.command('reset')
                runtime.busy = runtime.task_running = False
                task = uuid4().hex
                runtime.store.save(dict(task_id=task, target='A', state='completed', saved_at='2026'), {})
                runtime.command('new')
                self.assertEqual(len(runtime.store.list()), 1)
                self.assertIsNone(runtime.display)
            finally:
                runtime.busy = False; runtime.safe = True; runtime.close()

    def test_unfinished_task_marker_blocks_new_motion_after_restart(self):
        with TemporaryDirectory() as directory:
            (Path(directory) / 'active-task.json').write_text('{}')
            runtime = Runtime(directory, headless=True)
            try:
                self.assertFalse(runtime.safe)
                with self.assertRaises(ValueError): runtime.command('exit')
                runtime.connected = True
                with self.assertRaises(ValueError): runtime.command('start', dict(target='A'))
                self.assertFalse(runtime.busy)
            finally:
                runtime.safe = True; runtime.close()

    def test_exit_p2_does_not_request_provider_stop(self):
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            called = []
            runtime.stop_provider = lambda: called.append('stop')
            runtime.command('exit')
            self.assertTrue(runtime.closed.wait(2))
            runtime.thread.join(2)
            self.assertEqual(called, [])

    def test_stop_recheck_keeps_original_result_and_rejects_uncertain_command(self):
        from types import SimpleNamespace
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            try:
                task = uuid4().hex; runtime.current_id = task
                view = dict(task_id=task, target='A', state='failed', reason='STOP_UNVERIFIED', saved_at='2026')
                runtime.store.save(view, {})
                runtime.connected = True; runtime.safe = False
                runtime.last_environment = SimpleNamespace(episode_id='same', stop_vehicle=lambda *args: dict(stop_verified=True))
                runtime.last_result = dict(command_uncertain=True)
                with self.assertRaises(ValueError): runtime.verify_stop()
                self.assertFalse(runtime.safe)
                runtime.last_result = dict(command_uncertain=False)
                runtime.verify_stop()
                self.assertTrue(runtime.safe)
                self.assertEqual(runtime.store.load(task), view)
                self.assertEqual(len(list(runtime.store.directory(task).glob('stop-check-*.json'))), 1)
            finally:
                runtime.safe = True; runtime.close()

    def test_startup_partial_identity_is_a_valid_console_state(self):
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            try:
                runtime.info = dict(pid=123, directory=directory)
                self.assertIsNone(runtime.snapshot()['identity'])
            finally: runtime.close()

    def test_detached_frames_are_retained_and_marked_historical(self):
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            try:
                runtime.cached_frames['gazebo'] = b'last-frame'
                runtime.cached_stamps['gazebo'] = 123.
                self.assertEqual(runtime.image('gazebo'), b'last-frame')
                self.assertEqual(runtime.frame_status()['gazebo'], dict(mode='历史画面', captured_at=123.))
            finally: runtime.close()

    def test_optional_camera_failure_does_not_block_provider_readiness(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        import subprocess
        from feedback_agent.demo.provider import ProviderHooks
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'profile.json').write_text(json.dumps(dict(launch_id='launch-owned')))
            (root / 'scenario.json').write_text(json.dumps(dict(world='empty')))
            (root / 'launch-command.json').write_text(json.dumps(dict(ros_domain_id=148)))
            adapter = SimpleNamespace(transport=SimpleNamespace(base_url='http://127.0.0.1:1'))
            with patch('feedback_agent.demo.provider.subprocess.run', side_effect=subprocess.TimeoutExpired('camera', 12)), \
                 patch('feedback_agent.demo.provider.process_stamp', return_value='123'):
                ProviderHooks().ready(adapter, dict(run_id='owned'), root)
            self.assertTrue((root / 'provider-ready.json').exists())
            self.assertEqual(json.loads((root/'provider-ready.json').read_text())['ros_domain'],148)
            self.assertIn('unavailable', (root / 'camera.log').read_text())


if __name__ == '__main__': unittest.main()
