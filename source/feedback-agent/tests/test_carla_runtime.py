import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock
from feedback_agent.demo.carla_runtime import CarlaRuntime

class CarlaRuntimeTests(unittest.TestCase):
    def test_terminal_candidate_can_be_selected_at_runtime_entry(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock())
            with patch('feedback_agent.demo.carla_runtime.threading.Thread') as thread:
                task=runtime.start('s_bend','baseline_terminal')
            self.assertEqual(runtime.controller,'baseline_terminal')
            self.assertEqual(runtime.task_id,task)
            thread.return_value.start.assert_called_once()
    def test_start_retry_retains_live_owned_server_handle(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            p1=Path(folder)/'p1';exe=p1/'.runtime/carla-0.9.15/WindowsNoEditor/CarlaUE4.exe'
            exe.parent.mkdir(parents=True);exe.write_bytes(b'test placeholder')
            runtime=CarlaRuntime(Path(folder)/'runs',p1,Mock());existing=Mock();existing.poll.return_value=None
            runtime.server_process=existing
            with patch('feedback_agent.demo.carla_runtime.socket.create_connection',side_effect=OSError),patch(
                    'feedback_agent.demo.carla_runtime.subprocess.Popen') as launch,patch(
                    'feedback_agent.demo.carla_runtime.time.monotonic',side_effect=[0.,61.]):
                launch.return_value.poll.return_value=None
                with self.assertRaises(ValueError):runtime._ensure_server()
                launch.assert_not_called()
            self.assertIs(runtime.server_process,existing)
    def test_map_family_restart_only_for_owned_idle_server(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock());runtime.server_process=Mock()
            runtime.server_family='town';runtime.stop_owned_server=Mock()
            runtime.prepare_family('s_bend');runtime.stop_owned_server.assert_called_once()
            runtime.server_process=None;runtime.stop_owned_server.reset_mock();runtime.server_family='town'
            runtime.prepare_family('s_bend');runtime.stop_owned_server.assert_not_called()
    def test_restart_restores_terminal_result_as_history_only(self):
        with tempfile.TemporaryDirectory() as folder:
            task=Path(folder)/'saved';task.mkdir()
            (task/'result.json').write_text(json.dumps(dict(status='passed',reason='GOAL_VERIFIED',samples=[],
                reference_world_rear_axle_m=[[0,0],[1,0]],run_id='r',episode_id='e',action_id='a')))
            runtime=CarlaRuntime(Path(folder),Mock(),Mock());snapshot=runtime.snapshot()
            self.assertEqual(snapshot['phase'],'passed');self.assertEqual(snapshot['task_id'],'saved')
            self.assertFalse(snapshot['active']);self.assertFalse(snapshot['live'])
            self.assertEqual(snapshot['reference']['run_id'],'r')
    def test_profiles_and_double_start_are_rejected_before_spawn(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock())
            with self.assertRaises(ValueError):runtime.start('arbitrary')
            with self.assertRaises(ValueError):runtime.start('curve','arbitrary')
            runtime.active=True
            with self.assertRaises(ValueError):runtime.start('curve')

    def test_cancel_only_requests_and_terminal_retained(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock())
            with self.assertRaises(ValueError):runtime.cancel()
            runtime.active=True;runtime.directory=Path(folder)
            runtime.cancel()
            self.assertTrue((Path(folder)/'cancel.request').exists())
            self.assertEqual(runtime.phase,'cancelling')
            runtime.active=False;runtime.phase='passed';runtime.result={'status':'passed'}
            self.assertEqual(runtime.snapshot()['phase'],'passed')
            self.assertFalse(runtime.snapshot()['live'])

    def test_partial_stream_line_does_not_lose_sample(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock());runtime.directory=Path(folder)
            event={'kind':'sample','run_id':'r','episode_id':'e','action_id':'a','frame':1,'sim_time_s':.1,'state':{'x_m':1,'y_m':2}}
            path=Path(folder)/'telemetry.ndjson';encoded=json.dumps(event)
            path.write_text(encoded[:30]);runtime.read_stream()
            self.assertEqual(runtime.samples,[])
            with path.open('a') as handle:handle.write(encoded[30:]+'\n')
            runtime.read_stream();runtime.read_stream()
            self.assertEqual(len(runtime.samples),1)

    def test_observation_failure_cancels_but_keeps_supervision_until_exit(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            runtime=CarlaRuntime(Path(folder),Mock(),Mock());runtime.active=True
            runtime.directory=Path(folder);child=Mock()
            child.poll.side_effect=[None,None,0]
            runtime.read_stream=Mock(side_effect=ValueError('BAD_STREAM'))
            with patch('feedback_agent.demo.carla_runtime.time.sleep'):
                runtime.watch_process(child,runtime.directory)
            self.assertTrue(runtime.active)
            self.assertTrue((Path(folder)/'cancel.request').exists())
            self.assertEqual(runtime.phase,'cancelling')
