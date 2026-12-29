"""External reference input and test-generator separation regressions."""
import ast
import json
import math
from pathlib import Path
import tempfile
import unittest

from vehicle_execution.execution.api import Facade, start_server
from vehicle_execution.execution import Execution
from vehicle_execution.control_contract import load_routes, validate_path
from route_fixtures import make_routes


class ReferenceTests(unittest.TestCase):
    def test_generator_cli_and_portable_rerun_use_recorded_reference(self):
        import os
        import subprocess
        import sys
        root = Path(__file__).resolve().parents[1]
        environment = os.environ.copy()
        environment['PYTHONPATH'] = str(root / 'src')
        with tempfile.TemporaryDirectory() as directory:
            routes = Path(directory) / 'routes.json'
            subprocess.run([sys.executable, str(root / 'scripts/generate_test_routes.py'),
                            '--goal', '2', '0', '--point-id', 'demo', '--output', str(routes)],
                           check=True, capture_output=True, text=True, env=environment)
            first = subprocess.run([sys.executable, '-m', 'vehicle_execution', 'run',
                                    '--routes', str(routes), '--target', 'demo', '--output', directory],
                                   check=True, capture_output=True, text=True, env=environment)
            original = json.loads(first.stdout)
            routes.unlink()  # Rerun must use the saved reference, not the original input file.
            repeated = subprocess.run([sys.executable, '-m', 'vehicle_execution', 'rerun',
                                       '--run-dir', original['run_dir'], '--output', directory],
                                      check=True, capture_output=True, text=True, env=environment)
            result = json.loads(repeated.stdout)
            self.assertEqual(result['status']['state'], 'succeeded')
            self.assertEqual(result['final_position_delta_m'], 0)

    def test_no_implicit_generation(self):
        engine = Execution()
        with self.assertRaisesRegex(ValueError, 'REFERENCE_REQUIRED'):
            engine.navigate_to('missing', engine.episode_id, 'A')
        self.assertIsNone(engine.active)
        self.assertEqual(engine.actions, {})
        root = Path(__file__).resolve().parents[1] / 'src/vehicle_execution'
        for source in root.rglob('*.py'):
            tree = ast.parse(source.read_text(encoding='utf-8'))
            self.assertFalse(any(isinstance(n, ast.FunctionDef) and n.name == 'plan' for n in ast.walk(tree)))
            # Check actual dependencies; CLI help may legitimately name the generator script.
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom):
                    self.assertNotIn('generate_test_routes', node.module or '')
                elif isinstance(node, ast.Import):
                    self.assertFalse(any('generate_test_routes' in alias.name for alias in node.names))

    def test_custom_reference_is_copied_idempotent_and_reaches_goal(self):
        engine = Execution()
        points = [[i / 10, 0] for i in range(21)]
        original = [p[:] for p in points]
        args = dict(request_id='upstream', episode_id=engine.episode_id,
                    point_id='dock', points=points, frame_id='world')
        facade = Facade(engine)
        action = facade.call('follow_path', args)
        self.assertEqual(facade.call('follow_path', args), action)
        points[1][1] = 0.1
        self.assertEqual(engine.actions[action['action_id']]['path'], [tuple(p) for p in original])
        with self.assertRaisesRegex(ValueError, 'REQUEST_CONFLICT'):
            facade.call('follow_path', args)
        for _ in range(500):
            engine.step()
            if not engine.active:
                break
        self.assertEqual(engine.get_action(engine.episode_id, action['action_id'])['state'], 'succeeded')
        self.assertEqual(engine.targets['dock'], (2, 0))
        with tempfile.TemporaryDirectory() as directory:
            saved = engine.save(directory, [])
            manifest = json.loads((saved / 'manifest.json').read_text())
            self.assertEqual(manifest['reference_paths'][0], original)

    def test_invalid_reference_is_rejected_without_action(self):
        invalid = [[], [[0, 0]], [[0, 0], [math.nan, 0]], [[0, 0], [math.inf, 0]],
                   [[0, 0], [True, 1]], [[0, 0], [0, 0]], [[0, 0], [1, 2, 3]],
                   [[0, 0]] * 2049]
        engine = Execution()
        for points in invalid:
            with self.subTest(points=str(points)[:60]), self.assertRaises(ValueError):
                engine.follow_path('bad', engine.episode_id, 'new', points)
        with self.assertRaises(ValueError):
            engine.follow_path('frame', engine.episode_id, 'new', [[0, 0], [1, 0]], 'odom')
        self.assertIsNone(engine.active)
        self.assertNotIn('new', engine.targets)
        with self.assertRaisesRegex(ValueError, 'endpoint'):
            engine.follow_path('end', engine.episode_id, 'A', [[0, 0], [1, 0]])
        with self.assertRaisesRegex(ValueError, 'old episode'):
            engine.follow_path('old', 'old', 'new', [[0, 0], [1, 0]])

    def test_route_file_round_trip_and_bad_documents(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'routes.json'
            routes = make_routes()
            path.write_text(json.dumps(dict(frame_id='world', routes=routes)), encoding='utf-8')
            self.assertEqual(load_routes(path), routes)
            for document in ([], {}, dict(frame_id='odom', routes=routes), dict(frame_id='world', routes={'A': []})):
                path.write_text(json.dumps(document), encoding='utf-8')
                with self.assertRaises(ValueError):
                    load_routes(path)

    def test_http_accepts_reference_larger_than_old_body_limit(self):
        from urllib.request import Request, urlopen
        engine = Execution()
        server = start_server(Facade(engine), 0)
        try:
            points = [[i / 100, 0] for i in range(2048)]
            body = json.dumps(dict(method='follow_path', arguments=dict(
                request_id='http-path', episode_id=engine.episode_id, point_id='long',
                points=points, frame_id='world'))).encode()
            self.assertGreater(len(body), 16384)
            with urlopen(Request(f'http://127.0.0.1:{server.server_port}/tool', data=body,
                                 headers={'Content-Type': 'application/json'})) as response:
                self.assertEqual(json.load(response)['result']['state'], 'accepted')
        finally:
            server.shutdown()
            server.server_close()
