from copy import deepcopy
import unittest

from feedback_agent.demo.carla_controller_selection import controller_profile


class ControllerSelectionTests(unittest.TestCase):
    def test_terminal_candidate_is_explicit_and_preserves_input(self):
        source = dict(controller_settings=dict(reference_mode='arc_length', acceleration_profile='target_hold'))
        before = deepcopy(source)
        candidate = controller_profile(source, 'baseline_terminal')
        self.assertEqual(source, before)
        self.assertEqual(candidate['controller'], 'baseline')
        self.assertEqual(candidate['controller_selection'], 'baseline_terminal')
        self.assertEqual(candidate['controller_settings']['heading_profile'], 'terminal_taper')
        self.assertTrue(candidate['controller_settings']['goal_speed_approach'])

    def test_existing_selections_preserve_explicit_controller_settings(self):
        for name in ('baseline', 'stanley'):
            source = dict(controller_settings=dict(reference_mode='arc_length', heading_weight=1.))
            result = controller_profile(source, name)
            self.assertEqual(result['controller'], name)
            self.assertEqual(result['controller_settings'], source['controller_settings'])
            self.assertNotIn('goal_speed_approach', result['controller_settings'])
        with self.assertRaises(ValueError):
            controller_profile(source, 'unknown')
