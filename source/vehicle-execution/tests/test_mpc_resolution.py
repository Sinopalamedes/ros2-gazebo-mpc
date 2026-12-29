import unittest
from vehicle_execution.control import Config,State,create_controller


class ResolutionTests(unittest.TestCase):
    def test_explicit_resolution_preserves_bounds_and_default(self):
        for count in (5,9,17):
            controller=create_controller('baseline',dict(reference_mode='arc_length',steering_samples=count))
            _,_,diagnostic=controller(State(),[[0.,0.],[5.,0.]],0.,Config())
            candidates=diagnostic['candidate_costs']
            self.assertEqual(len(candidates),count*3)
            self.assertTrue(all(abs(c['steer_rad'])<=Config().steer_rate*Config().dt for c in candidates))

    def test_invalid_resolution_rejected(self):
        for value in (True,4,9.,100):
            with self.assertRaises(ValueError):create_controller('baseline',dict(reference_mode='arc_length',steering_samples=value))
