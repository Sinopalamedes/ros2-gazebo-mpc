import math
import unittest
from vehicle_execution.control.longitudinal_metrics import summarize


def row(x, y, speed, status='finite_candidates_optimal'):
    return {'observation': {'vehicle_state': dict(x_m=x, y_m=y, speed_mps=speed)},
            'diagnostic': {'solver_status': status}}


class LongitudinalMetricsTests(unittest.TestCase):
    def test_online_target_is_used_and_invalid_target_is_rejected(self):
        sample = row(1, 0, .8)
        sample['diagnostic']['target_speed_mps'] = .8
        result = summarize([sample], [[0,0],[12,0]], dict(max_speed=1, max_accel=1))
        self.assertEqual(result['speed_rms_mps'], 0)
        sample['diagnostic']['target_speed_mps'] = float('nan')
        with self.assertRaises(ValueError):
            summarize([sample], [[0,0],[12,0]], dict(max_speed=1, max_accel=1))

    def test_supervisory_brake_excluded_even_when_solver_status_is_success(self):
        result = summarize([row(2.85, 0, 0)], [[0, 0], [3, 0]],
                           dict(max_speed=1, max_accel=1, position_tolerance=.2))
        self.assertEqual(result['speed_samples'], 0)
        self.assertEqual(result['supervisory_stop_samples'], 1)
        self.assertIsNone(result['speed_rms_mps'])

    def test_reference_and_exclusion_of_stopping(self):
        result = summarize([row(0, 0, 0), row(1, 0, .9), row(3.05, 0, 0, 'stopping')],
                           [[0, 0], [3, 0]], dict(max_speed=1, max_accel=1))
        self.assertEqual(result['speed_samples'], 2)
        self.assertAlmostEqual(result['speed_rms_mps'], math.sqrt(1.01/2))
        self.assertEqual(result['cruise_samples'], 1)
        self.assertAlmostEqual(result['cruise_rms_mps'], .1)
        self.assertAlmostEqual(result['max_overshoot_m'], .05)

    def test_rotated_terminal_and_transient_overshoot(self):
        result = summarize([row(5, 2.15, .1), row(5, 1.95, 0, 'stopping')],
                           [[5, 0], [5, 2], [5, 2]], dict(max_speed=1, max_accel=1))
        self.assertAlmostEqual(result['max_overshoot_m'], .15)
        self.assertAlmostEqual(result['terminal_signed_error_m'], -.05)
        self.assertIsNone(result['cruise_rms_mps'])

    def test_reverse_tangent_and_invalid_data(self):
        result = summarize([row(-.1, 0, 0)], [[2, 0], [0, 0]], dict(max_speed=1, max_accel=1))
        self.assertAlmostEqual(result['max_overshoot_m'], .1)
        for rows, path in (([], [[0, 0], [1, 0]]), ([row(0, 0, 0)], [[0, 0], [0, 0]]),
                           ([row(0, 0, float('nan'))], [[0, 0], [1, 0]])):
            with self.assertRaises(ValueError):
                summarize(rows, path, dict(max_speed=1, max_accel=1))
