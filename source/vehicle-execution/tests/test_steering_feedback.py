import math
import unittest

from vehicle_execution.observability.steering import equivalent_steer, SteeringFeedback


class SteeringFeedbackTests(unittest.TestCase):
    def test_ackermann_geometry_and_mirror(self):
        for delta in (0, .1, -.1, .5, -.5):
            k = math.tan(delta)/1.2
            left = math.atan(1.2*k/(1-.4*k))
            right = math.atan(1.2*k/(1+.4*k))
            result = equivalent_steer(left, right, 1.2, .8)
            self.assertAlmostEqual(result['equivalent_steer_rad'], delta)
            self.assertLess(result['curvature_disagreement_inv_m'], 1e-12)

    def test_causal_freshness_and_invalid_samples(self):
        f = SteeringFeedback(1, .8)
        names = ['front_right_steer', 'front_left_steer']
        self.assertIsNone(f.append(10, names, [float('nan'), 0]))
        self.assertIsNone(f.append(10, [names[0]]*2, [0, 0]))
        self.assertIsNotNone(f.append(100000000, names, [-.1, -.1]))
        self.assertFalse(f.at(99999999)['valid'])
        self.assertTrue(f.at(150000000)['valid'])
        self.assertFalse(f.at(200000000)['valid'])
        self.assertIsNone(f.append(100000000, names, [0, 0]))
        self.assertEqual(f.rejected, 3)

    def test_impossible_geometry_rejected(self):
        for args in [(0, 0, 0, .8), (math.pi/2, 0, 1, .8), (0, 0, 1, float('inf'))]:
            with self.assertRaises(ValueError): equivalent_steer(*args)
