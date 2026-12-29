import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import uuid4

from feedback_agent.demo.result_store import ResultStore
from feedback_agent.demo.runtime import Journal, Runtime


class HistoryLatencyTests(unittest.TestCase):
    def test_pending_task_does_not_display_old_action_as_current(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                runtime.running_view=dict(task_id='old',action_id='old-action',state='completed')
                runtime.current_id='new';runtime.task_running=True
                view=runtime.snapshot()['task']
                self.assertEqual(view['task_id'],'new');self.assertIsNone(view['action_id'])
                self.assertEqual(view['state'],'starting')
                self.assertEqual(runtime.running_view['action_id'],'old-action')
            finally:runtime.task_running=False;runtime.close()

    def test_test_event_cannot_cancel_old_action_while_new_task_prepares(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                runtime.running_view=dict(task_id='old',action_id='old-action')
                runtime.current_id='new';runtime.task_running=True
                with self.assertRaisesRegex(ValueError,'NO_BOUND_ACTION'):
                    runtime.command('provider_event',dict(task_id='new'))
            finally:runtime.task_running=False;runtime.close()

    def test_warm_poll_never_reads_disk_and_returns_detached_rows(self):
        with TemporaryDirectory() as root:
            store=ResultStore(root);identifier=uuid4().hex
            store.save(dict(task_id=identifier,target='A',state='completed',saved_at='1'),{})
            store.list()
            with patch.object(Path,'read_text',side_effect=AssertionError('poll read disk')):
                rows=store.list();rows[0]['target']='corrupted'
                self.assertEqual(store.list()[0]['target'],'A')

    def test_save_updates_warm_index_and_reopen_restores(self):
        with TemporaryDirectory() as root:
            store=ResultStore(root);self.assertEqual(store.list(),[])
            identifier=uuid4().hex
            store.save(dict(task_id=identifier,target='A',state='completed',saved_at='1'),{})
            self.assertEqual(store.list()[0]['task_id'],identifier)
            self.assertEqual(ResultStore(root).list(),store.list())

    def test_external_changes_require_explicit_refresh(self):
        with TemporaryDirectory() as root:
            store=ResultStore(root);self.assertEqual(store.list(),[])
            identifier=uuid4().hex;directory=store.directory(identifier);directory.mkdir()
            (directory/'view.json').write_text(json.dumps(dict(task_id=identifier,saved_at='1')))
            self.assertEqual(store.list(),[])
            self.assertEqual(store.list(refresh=True)[0]['task_id'],identifier)

    def test_journal_stamps_same_host_event_without_changing_identity(self):
        stream=io.StringIO();events=[];journal=Journal(stream,SimpleNamespace(publish=events.append))
        with patch('feedback_agent.demo.runtime.time.time_ns',return_value=123),patch('feedback_agent.demo.runtime.time.monotonic_ns',return_value=456):
            journal.write(json.dumps(dict(index=0,event='intent',request_id='same')))
        event=json.loads(stream.getvalue())
        self.assertEqual(event,events[0]);self.assertEqual(event['request_id'],'same')
        self.assertEqual(event['recorded_wall_time_ns'],123);self.assertEqual(event['recorded_monotonic_ns'],456)


if __name__=='__main__':unittest.main()
