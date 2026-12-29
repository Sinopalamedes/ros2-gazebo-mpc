import math
import unittest

from vehicle_execution.observability.lidar_observation import summarize_scan


class LidarObservationTests(unittest.TestCase):
    def test_valid_returns_and_forward_sector(self):
        result=summarize_scan([.4,2.,float('inf'),1.,float('nan')],-math.pi,math.pi/2,.05,8.)
        self.assertEqual(result['nearest_m'],.4)
        self.assertEqual(result['front_min_m'],1.)
        self.assertEqual(result['valid_returns'],3)

    def test_clear_scan_is_valid_with_unknown_hit_distance(self):
        result=summarize_scan([float('inf')]*360,-math.pi,math.pi/180,.05,8.)
        self.assertIsNone(result['front_min_m'])
        self.assertEqual(result['beams'],360)

    def test_empty_or_invalid_scan_is_rejected(self):
        for ranges,increment in [([],1.),([1.],float('nan')),([1.],0.)]:
            with self.subTest(ranges=ranges,increment=increment),self.assertRaises(ValueError):
                summarize_scan(ranges,0.,increment,.05,8.)
