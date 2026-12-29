"""Module boundaries and recursive run provenance regression tests."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from vehicle_execution.execution import Execution


class SourceLayoutTests(unittest.TestCase):
    def test_gazebo_launcher_keeps_unix_line_endings(self):
        launcher = Path(__file__).resolve().parents[1] / 'scripts/run_gazebo.sh'
        self.assertNotIn(b'\r', launcher.read_bytes(), 'Bash launcher must use LF on WSL/Linux')

    def test_domain_and_recording_import_without_ros_or_presentation(self):
        root = Path(__file__).resolve().parents[1]
        code = '''
import builtins
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name.startswith(('rclpy', 'geometry_msgs', 'nav_msgs', 'tf2_', 'gz.',
                        'vehicle_execution.ros', 'vehicle_execution.observability.visualization')):
        raise AssertionError('Unexpected dependency: ' + name)
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
from vehicle_execution.control.model import Config, State
from vehicle_execution.control.mpc import control
from vehicle_execution.control_contract import validate_path, validated_state
from vehicle_execution.execution import Execution
from vehicle_execution.execution.api import Facade
from vehicle_execution.observability.recording import Recorder
'''
        environment = os.environ.copy()
        environment['PYTHONPATH'] = str(root / 'src')
        result = subprocess.run([sys.executable, '-c', code], env=environment,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_execution_ros_entry_does_not_depend_on_visualization_node(self):
        path = Path(__file__).resolve().parents[1] / 'src/vehicle_execution/ros/vehicle_node.py'
        imports = [node.module or '' for node in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
                   if isinstance(node, ast.ImportFrom)]
        self.assertNotIn('vehicle_execution.observability.visualization', imports)
        self.assertIn('vehicle_execution.ros.messages', imports)

    def test_manifest_hash_changes_when_nested_algorithm_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / 'vehicle_execution'
            (package / 'execution').mkdir(parents=True)
            (package / 'control').mkdir()
            entry = package / 'execution/engine.py'
            entry.write_text('# execution\n', encoding='utf-8')
            algorithm = package / 'control/mpc.py'
            algorithm.write_text('# algorithm v1\n', encoding='utf-8')
            engine = Execution()
            with patch('vehicle_execution.execution.engine.__file__', str(entry)):
                first = engine.save(root / 'first', [])
                algorithm.write_text('# algorithm v2\n', encoding='utf-8')
                second = engine.save(root / 'second', [])
            one = json.loads((first / 'manifest.json').read_text())['source_sha256']
            two = json.loads((second / 'manifest.json').read_text())['source_sha256']
            self.assertNotEqual(one, two)
