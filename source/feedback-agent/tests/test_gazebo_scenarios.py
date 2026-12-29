import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.demo.gazebo_scenarios import load_suite, world_map, assess, run_suite, save, open_transports

ROOT = Path(__file__).resolve().parents[1]


class GazeboScenariosTests(unittest.TestCase):
    def test_optional_speed_and_algorithm_must_be_explicit_valid_values(self):
        with TemporaryDirectory() as directory:
            p=Path(directory)/'suite.json'
            for change in ({'desired_speed_mps':True},{'desired_speed_mps':1.1},
                           {'navigation_selection':{'local_planner':'unknown'}}):
                case=dict(self.cases[0],**change)
                save(p,dict(schema_version='p2-gazebo-suite-1',cases=[case]))
                with self.assertRaises(ValueError):load_suite(p)

    def setUp(self):
        self.cases = load_suite(ROOT / 'examples/gazebo/suite.json')

    def test_all_channels_ready_before_motion_and_failure_closes_workers(self):
        identity = dict(run_id='owned', episode_id='episode', backend='gazebo', contract_version='0.1')
        made = []
        class Client:
            closed = False
            def __init__(self, url, timeout_s): made.append(self); self.calls = 0
            def health(self): self.calls += 1; return dict(identity)
            def close(self): self.closed = True
        clients = open_transports('http://127.0.0.1:1', identity, Client)
        self.assertEqual(len(clients), 3)
        self.assertTrue(all(c.calls == 1 and not c.closed for c in clients))
        class Wrong(Client):
            def health(self): return dict(identity, run_id='other')
        made.clear()
        with self.assertRaisesRegex(ValueError, 'CHANNEL_IDENTITY_MISMATCH'):
            open_transports('http://127.0.0.1:1', identity, Wrong)
        self.assertEqual(len(made), 1)
        self.assertTrue(all(c.closed for c in made))
        class Fails(Client):
            def health(self):
                if len(made) == 2: raise OSError('startup unavailable')
                return dict(identity)
        made.clear()
        with self.assertRaises(OSError): open_transports('http://127.0.0.1:1', identity, Fails)
        self.assertEqual(len(made), 2)
        self.assertTrue(all(c.closed for c in made))

    def test_fixed_cases_and_invalid_inputs(self):
        self.assertEqual(len(self.cases), 5)
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'suite.json'
            for change in ({'id': '../escape'}, {'step_size_s': True}, {'goal_xy_m': [float('nan'), 0]},
                           {'world': 'unknown'}):
                case = dict(self.cases[0], **change)
                p.write_text(json.dumps(dict(schema_version='p2-gazebo-suite-1', cases=[case])))
                with self.assertRaises(ValueError): load_suite(p)

    def test_actual_generator_world_and_conservative_obstacle(self):
        path = ROOT.parent / 'vehicle-execution/scripts/generate_world.py'
        spec = importlib.util.spec_from_file_location('world_generator', path)
        module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'world.sdf'
            for case in self.cases:
                p.write_text(module.build(case['world'] == 'barrier', case['step_size_s']))
                grid = world_map(p, case)
                self.assertEqual(grid['cells'][20][22], int(case['world'] == 'barrier'))
            p.write_text(module.build(True).replace('0.3 5 1', '0.4 5 1'))
            with self.assertRaisesRegex(ValueError, 'UNREVIEWED_RUNTIME_WORLD'): world_map(p, self.cases[-1])
            p.write_text(module.build(False, .002))
            with self.assertRaisesRegex(ValueError, 'WORLD_STEP_MISMATCH'): world_map(p, self.cases[0])

    def fixture(self, output):
        output.mkdir()
        save(output / 'result.json', dict(state='completed', stop_verified=True,
             owned_cleanup=dict(remaining_pids=[]), io_workers_after_close=[]))
        save(output / 'profile.json', dict(config=dict(stop_speed=.05)))
        save(output / 'p1-report.json', dict(lateral_rms_m=.01, max_cross_track_error_m=.02,
             final_state=dict(x_m=7.98, y_m=0, speed_mps=0)))
        save(output / 'metrics.json', dict(footprint_replay='clear'))

    def test_arrival_cannot_hide_tracking_failure(self):
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'case'; self.fixture(p)
            self.assertTrue(assess(p, self.cases[0])['passed'])
            r = json.loads((p / 'p1-report.json').read_text()); r['max_cross_track_error_m'] = .28
            save(p / 'p1-report.json', r)
            self.assertIn('QUALITY_TRACKING_MAX_M', assess(p, self.cases[0])['errors'])

    def test_missing_cleanup_and_nonfinite_metrics_fail(self):
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'case'; self.fixture(p)
            save(p / 'result.json', dict(state='completed', stop_verified=True))
            r = json.loads((p / 'p1-report.json').read_text()); r['lateral_rms_m'] = None
            save(p / 'p1-report.json', r)
            errors = assess(p, self.cases[0])['errors']
            self.assertIn('CLEANUP_UNVERIFIED', errors)
            self.assertIn('QUALITY_TRACKING_RMS_M', errors)

    def test_repeat_spread_and_output_no_overwrite(self):
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'suite'
            def runner(output, case):
                output.mkdir()
                save(output / 'assessment.json', dict(passed=True, metrics=dict(goal_distance_m=.01 if output.name.endswith('01') else .09)))
            result = run_suite(p, self.cases[:1], 2, runner)
            self.assertFalse(result['passed'])
            self.assertFalse(result['comparisons'][0]['repeatability_verified'])
            with self.assertRaises(FileExistsError): run_suite(p, self.cases[:1], 2, runner)

    def test_suite_compares_actual_final_xy_not_radial_errors(self):
        with TemporaryDirectory() as directory:
            def runner(output, case):
                output.mkdir()
                x = 8.04 if output.name.endswith('01') else 7.96
                save(output/'assessment.json',dict(passed=True,metrics=dict(goal_distance_m=.04,final_xy_m=[x,0.])))
            result=run_suite(Path(directory)/'suite',self.cases[:1],2,runner)
            self.assertFalse(result['passed'])
            self.assertAlmostEqual(result['comparisons'][0]['final_position_spread_m'],.08)

    def test_missing_assessment_and_single_run_not_repeatability(self):
        with TemporaryDirectory() as directory:
            p = Path(directory) / 'suite'
            result = run_suite(p, self.cases[:1], 1, lambda output, case: None)
            self.assertFalse(result['passed'])
            self.assertFalse(result['comparisons'][0]['repeatability_verified'])

    def test_rejected_plan_requires_no_provider_motion(self):
        with TemporaryDirectory() as directory:
            p = Path(directory)
            save(p / 'result.json', dict(state='not_started', stop_verified=True, motion_submitted=False,
                                        owned_cleanup=dict(remaining_pids=[])))
            save(p / 'profile.json', dict(run_id='owned'))
            events = p / 'p1-runs/owned/events.jsonl'; events.parent.mkdir(parents=True)
            events.write_text('')
            self.assertTrue(assess(p, self.cases[-1])['passed'])
            events.write_text(json.dumps(dict(type='accepted')) + '\n')
            self.assertIn('PROVIDER_ACCEPTED_MOTION', assess(p, self.cases[-1])['errors'])

    def test_unexpected_planning_rejection_reports_cause_without_fake_tracking_metrics(self):
        with TemporaryDirectory() as directory:
            p=Path(directory)
            save(p/'result.json',dict(state='not_started',reason='SEARCH_EXHAUSTED',stop_verified=True,
                 motion_submitted=False,owned_cleanup=dict(remaining_pids=[])))
            save(p/'profile.json',dict(run_id='owned'))
            events=p/'p1-runs/owned/events.jsonl';events.parent.mkdir(parents=True);events.write_text('')
            result=assess(p,self.cases[0])
            self.assertFalse(result['passed'])
            self.assertIn('OUTCOME_MISMATCH',result['errors'])
            self.assertEqual(result['observed_reason'],'SEARCH_EXHAUSTED')
            self.assertEqual(result['metrics'],{})


if __name__ == '__main__': unittest.main()
