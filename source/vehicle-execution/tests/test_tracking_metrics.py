import math
import unittest

from vehicle_execution.control import State
from vehicle_execution.control.metrics import project_path, tracking_error, tracking_summary, METRIC_VERSION
from vehicle_execution.execution import Execution


class TrackingMetricsTests(unittest.TestCase):
    def test_distance_is_invariant_to_straight_segment_subdivision(self):
        sparse = [[0, 0], [5, 0]]
        dense = [[i/10, 0] for i in range(51)]
        for points in (sparse, dense):
            station, error, heading = project_path(2.35, .2, points)
            self.assertAlmostEqual(station, 2.35)
            self.assertAlmostEqual(error, .2)
            self.assertAlmostEqual(heading, 0)

    def test_clamped_endpoints_corner_tie_and_wrapped_heading(self):
        self.assertAlmostEqual(project_path(-1, 1, [[0, 0], [2, 0]])[1], math.sqrt(2))
        self.assertEqual(project_path(1, 0, [[0, 0], [1, 0], [1, 1]])[2], 0)
        self.assertAlmostEqual(tracking_error(State(yaw_rad=-math.pi+.1), [[1, 0], [0, 0]])['heading_error_rad'], .1)

    def test_runtime_reports_same_segment_distance_and_keeps_legacy_value(self):
        engine = Execution()
        engine.follow_path('metrics', engine.episode_id, 'test', [[0, 0], [5, 0]])
        row = engine.step(State(2.5, .1), .1)
        self.assertAlmostEqual(row['diagnostic']['cross_track_error_m'], .1)
        self.assertGreater(row['diagnostic']['nearest_point_distance_m'], 2)
        summary = tracking_summary([row])
        self.assertEqual(summary['metric_version'], METRIC_VERSION)
        self.assertAlmostEqual(summary['lateral_rms_m'], .1)
        self.assertEqual(tracking_summary([])['tracking_samples'], 0)
