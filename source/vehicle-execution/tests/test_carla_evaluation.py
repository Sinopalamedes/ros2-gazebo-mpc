import math
import unittest

from vehicle_execution.observability.carla_evaluation import evaluate


def sample(x, y=0., solve=.01):
    return {'state': {'x_m': x, 'y_m': y}, 'solve_s': solve}


class EvaluationTests(unittest.TestCase):
    def test_early_stop_is_not_overshoot(self):
        report = evaluate([[0, 0], [10, 0]], [sample(0), sample(9.9)], .1)
        self.assertAlmostEqual(report['final_longitudinal_offset_m'], -.1)
        self.assertEqual(report['terminal_overshoot_max_m'], 0.)
        self.assertAlmostEqual(report['final_position_error_m'], .1)

    def test_overshoot_is_retained_after_return(self):
        report = evaluate([[0, 0], [10, 0]], [sample(10.3), sample(9.95)], .1)
        self.assertAlmostEqual(report['terminal_overshoot_max_m'], .3)
        self.assertAlmostEqual(report['final_position_error_m'], .05)

    def test_rotated_route_and_absolute_geometry_errors(self):
        report = evaluate([[0, 0], [0, 10]], [sample(-.2, 5, .11), sample(.1, 10, .1)], .1)
        self.assertAlmostEqual(report['cross_track_rms_m'], math.sqrt(.025))
        self.assertAlmostEqual(report['cross_track_p95_m'], .2)
        self.assertEqual(report['solve_deadline_misses'], 1)
        self.assertAlmostEqual(report['solve_p95_s'], .11)

    def test_empty_samples_have_no_quality_claim(self):
        report = evaluate([[0, 0], [1, 0]], [], .1)
        self.assertEqual(report['samples'], 0)
        self.assertIsNone(report['cross_track_rms_m'])
        self.assertIsNone(report['terminal_overshoot_max_m'])

    def test_middle_of_bending_route_is_not_terminal_overshoot(self):
        report = evaluate([[0, 0], [5, 0], [5, 5], [0, 5]],
                          [sample(-.5, 0), sample(.1, 5)], .1)
        self.assertEqual(report['terminal_overshoot_max_m'], 0.)

    def test_invalid_geometry_and_nonfinite_data_rejected(self):
        for path, rows, dt in [([[0, 0], [0, 0]], [], .1),
                               ([[0, 0], [1, 0]], [sample(float('nan'))], .1),
                               ([[0, 0], [1, 0]], [], 0)]:
            with self.assertRaises(ValueError):
                evaluate(path, rows, dt)
