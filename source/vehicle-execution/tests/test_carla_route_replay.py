import copy
import unittest
from vehicle_execution.execution.carla_route import capture_route, replay_route, verify_map
from vehicle_execution.control import State


class RouteReplayTests(unittest.TestCase):
    def test_explicit_map_binding_requires_valid_digest(self):
        import json
        from pathlib import Path
        from vehicle_execution.execution.carla_tracking import validate_profile
        profile = json.loads((Path(__file__).parents[1]/'configs/carla-prius-baseline.json').read_text())
        for value in (None, '', 'bad', 'z'*64):
            profile['map_opendrive_sha256'] = value
            with self.assertRaises(ValueError):
                validate_profile(profile)
        profile['map_opendrive_sha256'] = 'a'*64
        validate_profile(profile)

    def test_map_content_match_and_mismatch(self):
        import hashlib
        digest = hashlib.sha256(b'<OpenDRIVE/>').hexdigest()
        self.assertEqual(verify_map('<OpenDRIVE/>', digest), digest)
        with self.assertRaises(ValueError):
            verify_map('<OpenDRIVE>changed</OpenDRIVE>', digest)

    def setUp(self):
        self.points = [[0., 0.], [.5, 0.], [1., 0.]]
        self.route = capture_route('Town01', self.points, 0.)

    def test_exact_points_and_immutable_input(self):
        points = replay_route(self.route, 'Town01', State(0, 0, 0, 0))
        self.assertEqual(points, self.points)
        points[0][0] = 20
        self.assertEqual(self.route['points'][0][0], 0.)

    def test_reject_digest_map_start_and_heading_mismatch(self):
        bad = copy.deepcopy(self.route); bad['points'][1][1] = .1
        for route, map_name, state in [(bad, 'Town01', State(0, 0, 0, 0)),
                (self.route, 'Town02', State(0, 0, 0, 0)),
                (self.route, 'Town01', State(.2, 0, 0, 0)),
                (self.route, 'Town01', State(0, 0, .2, 0))]:
            with self.assertRaises(ValueError):
                replay_route(route, map_name, state)

    def test_invalid_nonfinite_degenerate_and_sparse_routes(self):
        for points in ([[0, 0], [0, 0]], [[0, 0], [float('nan'), 0]], [[0, 0], [4, 0]]):
            with self.assertRaises(ValueError):
                capture_route('Town01', points, 0.)

    def test_heading_wrap(self):
        import math
        route = capture_route('Town01', self.points, math.pi)
        self.assertEqual(replay_route(route, 'Town01', State(0, 0, -math.pi, 0)), self.points)

    def test_nonfinite_measured_start_is_rejected(self):
        for state in (State(float('nan'), 0, 0, 0), State(0, float('inf'), 0, 0),
                      State(0, 0, float('nan'), 0)):
            with self.assertRaises(ValueError):
                replay_route(self.route, 'Town01', state)
