import copy
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from accept_mvp import assess


class MVPAcceptanceTests(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.profile = json.loads((root / 'configs/quality-profile.json').read_text())
        self.report = {'status': {'state': 'succeeded', 'reason_code': 'GOAL_VERIFIED'},
                       'stop_verified': True, 'final_state': {'speed_mps': 0.0},
                       'max_control_round_trip_s': .01}
        self.audit = {'samples': 20, 'lateral_rms_m': .02, 'lateral_max_m': .04,
                      'online_offline_max_delta_m': 0.0,
                      'timing': {'control_round_trip_s': {'samples': 20, 'max_s': .01}}}

    def test_normal_passes_existing_profile(self):
        self.assertEqual(assess('normal_A', 0, self.report, self.audit, True, self.profile), [])

    def test_success_exit_does_not_hide_wrong_reason_or_missing_stop(self):
        self.report['status'] = {'state': 'failed', 'reason_code': 'STALE_OBSERVATION'}
        self.report['stop_verified'] = False
        failures = assess('blocked', 0, self.report, self.audit, True, self.profile)
        self.assertIn('unexpected_terminal', failures)
        self.assertIn('stop_unverified', failures)

    def test_expected_fault_is_accepted_only_with_cleanup(self):
        self.report['status'] = {'state': 'failed', 'reason_code': 'NO_PROGRESS'}
        self.assertEqual(assess('blocked', 0, self.report, self.audit, True, self.profile), [])
        self.assertIn('cleanup_unverified', assess('blocked', 0, self.report, self.audit, False, self.profile))

    def test_quality_timing_and_missing_samples_fail(self):
        for key, value in [('lateral_rms_m', .07), ('lateral_max_m', .16), ('samples', 0),
                           ('online_offline_max_delta_m', .01)]:
            with self.subTest(key=key):
                audit = copy.deepcopy(self.audit)
                audit[key] = value
                self.assertTrue(assess('normal_C', 0, self.report, audit, True, self.profile))
        self.audit['timing']['control_round_trip_s']['max_s'] = .081
        self.assertIn('control_budget_exceeded', assess('normal_A', 0, self.report, self.audit, True, self.profile))

    def test_unknown_case_cannot_pass(self):
        self.assertIn('unknown_case', assess('typo', 0, self.report, self.audit, True, self.profile))

    def test_interrupted_run_without_final_state_is_reported(self):
        self.report['final_state'] = None
        self.assertIn('final_speed_invalid', assess('normal_A', 1, self.report, self.audit, False, self.profile))
