import math
import unittest
from types import SimpleNamespace as NS

from vehicle_execution.execution.carla_tracking import measured_state, actuator_command, validate_profile


class CarlaTrackingBoundaryTests(unittest.TestCase):
    def test_explicit_prepared_world_avoids_second_client_lookup(self):
        import json
        from pathlib import Path
        from unittest.mock import Mock
        from vehicle_execution.execution.carla_tracking import run_tracking
        profile=json.loads((Path(__file__).parents[1]/'configs/carla-prius-baseline.json').read_text())
        client=Mock();client.get_client_version.return_value='0.9.15';client.get_server_version.return_value='0.9.15'
        world=Mock();world.get_map.return_value.name='unexpected-map'
        result=run_tracking(client,Mock(),profile,prepared_world=world)
        self.assertEqual(result['reason'],'MAP_MISMATCH');client.get_world.assert_not_called()
    def test_left_handed_pose_is_converted_at_rear_axle(self):
        transform = NS(location=NS(x=10., y=20.), rotation=NS(yaw=90.))
        state = measured_state(transform, NS(x=0., y=2., z=0.), -1.2)
        self.assertAlmostEqual(state.x_m, 10.)
        self.assertAlmostEqual(state.y_m, -18.8)
        self.assertAlmostEqual(state.yaw_rad, -math.pi/2)
        self.assertEqual(state.speed_mps, 2.)

    def test_steering_sign_and_longitudinal_outputs_are_bounded(self):
        output = actuator_command(1., .3, .6, .4, .5)
        self.assertEqual(output, dict(throttle=.4, brake=0., steer=-.5))
        output = actuator_command(-10., -3., .6, .4, .5)
        self.assertEqual(output, dict(throttle=0., brake=1., steer=1.))

    def test_invalid_control_and_dimensions_are_rejected(self):
        for values in ((float('nan'),0.,.6,.4,.5), (0.,0.,0.,.4,.5), (0.,0.,.6,-.4,.5)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                actuator_command(*values)

    def test_bad_profile_rejected_before_vehicle_creation(self):
        import copy
        import json
        from pathlib import Path
        profile = json.loads((Path(__file__).parents[1]/'configs/carla-prius-baseline.json').read_text())
        validate_profile(profile)
        for key, value in (('spawn_index', -1), ('route_length_m', float('inf')),
                           ('throttle_gain', 0), ('rear_axle_offset_m', 100)):
            bad = copy.deepcopy(profile)
            bad[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_profile(bad)
        profile['control']['dt'] = .2
        with self.assertRaises(ValueError):
            validate_profile(profile)

    def test_invalid_profile_cannot_touch_world(self):
        from unittest.mock import Mock
        from vehicle_execution.execution.carla_tracking import run_tracking
        client = Mock()
        result = run_tracking(client, NS(), {})
        self.assertEqual(result['status'], 'blocked')
        client.get_world.assert_not_called()

    def test_missing_sdk_records_terminal_evidence(self):
        import json
        import tempfile
        from pathlib import Path
        from unittest.mock import patch
        from vehicle_execution.execution.carla_tracking import main
        profile = Path(__file__).parents[1]/'configs/carla-prius-baseline.json'
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/'result.json'
            argv = ['carla_tracking', '--profile', str(profile), '--output', str(output)]
            with patch('sys.argv', argv), patch('importlib.import_module', side_effect=ModuleNotFoundError('carla')):
                self.assertEqual(main(), 2)
            result = json.loads(output.read_text())
            self.assertEqual(result['status'], 'blocked')
            self.assertEqual(result['error_type'], 'ModuleNotFoundError')


if __name__ == '__main__':
    unittest.main()
