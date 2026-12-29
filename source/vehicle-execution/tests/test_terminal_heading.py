import unittest

from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control_contract import validate_control


class TerminalHeadingTests(unittest.TestCase):
    def test_goal_speed_can_restart_with_bounded_approach(self):
        controller = create_controller('baseline', dict(
            reference_mode='arc_length', acceleration_profile='target_hold',
            goal_margin_m=.02, heading_weight=1., goal_speed_approach=True))
        cfg = Config(max_accel=.8)
        accel, _, diagnostic = controller(State(.94384, 0., 0., 0.), [[0., 0.], [1., 0.]], 0., cfg)
        self.assertGreater(diagnostic['target_speed_mps'], 0.)
        self.assertGreater(accel, 0.)
        self.assertLess(accel, cfg.max_accel)
        validate_control(accel, 0., diagnostic, cfg)

    def test_approach_is_opt_in_and_invalid_settings_rejected(self):
        settings = dict(reference_mode='arc_length', acceleration_profile='target_hold', goal_margin_m=.02)
        cfg = Config(max_accel=.8)
        state, path = State(.94384, 0., 0., 0.), [[0., 0.], [1., 0.]]
        default = create_controller('baseline', settings)(state, path, 0., cfg)
        explicit = create_controller('baseline', dict(settings, goal_speed_approach=False))(state, path, 0., cfg)
        self.assertEqual(default[:2], explicit[:2])
        self.assertLessEqual(default[0], 0.)
        for value in (True, 1, 'yes'):
            with self.assertRaises(ValueError):
                create_controller('baseline', dict(reference_mode='arc_length', goal_speed_approach=value))

    def test_taper_preserves_far_heading_and_reduces_near_heading(self):
        settings = dict(reference_mode='arc_length', heading_weight=1.)
        original = create_controller('baseline', settings)
        taper = create_controller('baseline', dict(settings, heading_profile='terminal_taper'))
        cfg = Config()
        path = [[0., 0.], [10., 0.]]
        for x in (1., 9.5):
            state = State(x, .04, .01, .2)
            expected = min(1., (10.-x)/cfg.wheelbase)**2
            normal = original(state, path, 0., cfg)
            candidate = taper(state, path, 0., cfg)
            self.assertAlmostEqual(candidate[2]['effective_heading_weight'], expected)
            if x == 1.:
                self.assertEqual(candidate[:2], normal[:2])
                self.assertEqual(candidate[2]['cost'], normal[2]['cost'])
            else:
                for before, after in zip(normal[2]['candidate_costs'], candidate[2]['candidate_costs']):
                    self.assertAlmostEqual(after['heading_cost'], before['heading_cost']*expected)
                    self.assertEqual(after['position_cost'], before['position_cost'])
                    self.assertEqual(after['speed_cost'], before['speed_cost'])

    def test_invalid_profiles_rejected_at_factory(self):
        for settings in (
            dict(reference_mode='arc_length', heading_profile='unknown'),
            dict(reference_mode='legacy_index', heading_profile='terminal_taper'),
        ):
            with self.assertRaises(ValueError):
                create_controller('baseline', settings)
