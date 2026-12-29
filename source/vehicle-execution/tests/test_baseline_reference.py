import unittest
from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control.mpc import control, arc_references
from vehicle_execution.execution import Execution


class BaselineReferenceTests(unittest.TestCase):
    def test_same_straight_geometry_gives_same_decision_under_resampling(self):
        cfg = Config()
        legacy, corrected = [], []
        for spacing in (.05, .1, .2, 1.):
            path = [[i*spacing, 0] for i in range(round(20/spacing)+1)]
            legacy.append(control(State(x_m=2, speed_mps=.3), path, 0, cfg)[0])
            result = control(State(x_m=2, speed_mps=.3), path, 0, cfg, reference_mode='arc_length')
            corrected.append(result[0])
            self.assertEqual(result[2]['target_speed_mps'], 1)
        self.assertNotEqual(legacy[0], legacy[-1])
        self.assertEqual(corrected, [1.]*4)

    def test_interpolation_rotation_duplicates_and_endpoint(self):
        references = arc_references(State(y_m=1, speed_mps=1), [[0,0],[0,1],[0,1],[0,2],[0,2]], 1, Config())
        self.assertAlmostEqual(references[0][1], 1.1)
        self.assertEqual(references[-1], [0,2])
        self.assertTrue(all(p[0] == 0 for p in references))

    def test_explicit_selection_and_invalid_settings(self):
        self.assertIs(create_controller('baseline'), control)
        chosen = create_controller('baseline', {'reference_mode': 'arc_length'})
        self.assertEqual(chosen(State(), [[0,0],[20,0]], 0, Config())[2]['reference_mode'], 'arc_length')
        for settings in ({'reference_mode': 'unknown'}, {'position_weight': 3}):
            with self.assertRaises(ValueError):
                create_controller('baseline', settings)

    def test_supervisory_override_preserves_algorithm_command(self):
        engine = Execution()
        engine.follow_path('reference', engine.episode_id, 'test', [[0,0],[3,0]])
        engine.controller = lambda *args: (1., 0., {'algorithm_acceleration_mps2': 1.})
        result = engine.step(State(x_m=2.9, speed_mps=.1), .1)
        self.assertEqual(result['diagnostic']['algorithm_acceleration_mps2'], 1.)
        self.assertTrue(result['diagnostic']['supervisory_brake_override'])
        self.assertEqual(result['diagnostic']['applied_acceleration_mps2'], -1.)
