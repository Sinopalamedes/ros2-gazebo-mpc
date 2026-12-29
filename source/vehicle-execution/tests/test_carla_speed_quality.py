import unittest
from vehicle_execution.observability.carla_speed_quality import speed_quality
from vehicle_execution.execution.carla_tracking import validate_profile
import json
from pathlib import Path


def row(t,v,target=1.,remaining=5.):
    return dict(sim_time_s=t,state=dict(speed_mps=v),diagnostics=dict(
        target_speed_mps=target,remaining_distance_m=remaining))


class SpeedQualityTests(unittest.TestCase):
    def test_cruise_window_excludes_startup_and_endpoint(self):
        result=speed_quality([row(1,0),row(5,1.1),row(5.1,.9),row(6,.2,.2,1),
                              row(7,0,0,0),row(7.1,0,0,0)],1.,.05)
        self.assertEqual(result['cruise_samples'],2)
        self.assertAlmostEqual(result['cruise_error_rms_mps'],.1)
        self.assertAlmostEqual(result['peak_overspeed_mps'],.1)
        self.assertAlmostEqual(result['terminal_low_speed_duration_s'],.1)

    def test_empty_cruise_is_not_zero_error(self):
        self.assertIsNone(speed_quality([],1.,.05)['cruise_error_rms_mps'])

    def test_nonfinite_and_nonmonotonic_rejected(self):
        for rows in ([row(5,float('nan'))],[row(5,1),row(5,1)]):
            with self.assertRaises(ValueError):speed_quality(rows,1.,.05)

    def test_spawn_perturbation_is_bounded(self):
        profile=json.loads((Path(__file__).parents[1]/'configs/carla-prius-baseline.json').read_text())
        for key in ('spawn_lateral_m','spawn_yaw_offset_rad'):
            for value in (.1,float('nan'),True):
                profile[key]=value
                with self.assertRaises(ValueError):validate_profile(profile)
            profile[key]=.03
        validate_profile(profile)
