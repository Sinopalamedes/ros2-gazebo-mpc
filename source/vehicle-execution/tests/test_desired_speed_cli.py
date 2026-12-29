"""Real mathematical CLI run/rerun preserves task speed; never Gazebo evidence."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class DesiredSpeedCliTests(unittest.TestCase):
    def test_measured_feedback_mode_cannot_run_on_mathematical_plant(self):
        project=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);route=root/'route.json'
            route.write_text(json.dumps(dict(frame_id='world',routes={'S':[[0,0],[2,0]]})))
            result=subprocess.run([sys.executable,'-m','vehicle_execution','run','--routes',str(route),
                '--controller-config',str(project/'configs/baseline-recovery-dynamic.json'),'--target','S','--output',str(root/'runs')],
                cwd=project,env=dict(os.environ,PYTHONPATH=str(project/'src')),capture_output=True,text=True,timeout=20)
            self.assertEqual(result.returncode,2)
            self.assertIn('requires real joint feedback',result.stderr)
            self.assertFalse((root/'runs').exists())

    def test_run_and_rerun_preserve_task_speed(self):
        project=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);route=root/'route.json';settings=root/'settings.json'
            route.write_text(json.dumps(dict(frame_id='world',routes={'S':[[0,0],[1.2,0]]},desired_speeds_mps={'S':.3})))
            settings.write_text(json.dumps({'reference_mode':'arc_length'}))
            env=dict(os.environ,PYTHONPATH=str(project/'src'))
            command=[sys.executable,'-m','vehicle_execution','run','--routes',str(route),'--target','S',
                     '--controller','baseline','--controller-config',str(settings),'--output',str(root/'runs')]
            first=subprocess.run(command,cwd=project,env=env,capture_output=True,text=True,timeout=20)
            self.assertEqual(first.returncode,0,first.stderr)
            result=json.loads(first.stdout)
            manifest=json.loads((Path(result['run_dir'])/'manifest.json').read_text())
            self.assertEqual(manifest['reference_desired_speeds_mps'],[.3])
            repeated=subprocess.run([sys.executable,'-m','vehicle_execution','rerun','--run-dir',result['run_dir'],
                '--output',str(root/'repeated')],cwd=project,env=env,capture_output=True,text=True,timeout=20)
            self.assertEqual(repeated.returncode,0,repeated.stderr)
            again=json.loads(repeated.stdout)
            self.assertEqual(json.loads((Path(again['run_dir'])/'manifest.json').read_text())['reference_desired_speeds_mps'],[.3])
            self.assertLess(again['final_position_delta_m'],1e-10)
