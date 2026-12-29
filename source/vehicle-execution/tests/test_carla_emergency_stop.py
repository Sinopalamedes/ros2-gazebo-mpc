import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from vehicle_execution.execution.carla_tracking import emergency_stop


class EmergencyStopTests(unittest.TestCase):
    def test_requires_measured_low_speed_window(self):
        vehicle=Mock();vehicle.get_velocity.return_value=NS(x=0.,y=0.,z=0.)
        world=Mock();world.tick.side_effect=range(20)
        sdk=NS(VehicleControl=lambda **kw:kw)
        result=emergency_stop(world,vehicle,sdk)
        self.assertTrue(result['verified']);self.assertGreaterEqual(len(result['samples']),6)
        self.assertEqual(vehicle.apply_control.call_args.args[0]['brake'],1.)

    def test_moving_vehicle_is_not_reported_stopped(self):
        vehicle=Mock();vehicle.get_velocity.return_value=NS(x=1.,y=0.,z=0.)
        world=Mock();world.tick.return_value=1
        result=emergency_stop(world,vehicle,NS(VehicleControl=lambda **kw:kw))
        self.assertFalse(result['verified'])

    def test_repeated_frame_is_not_a_dwell_window(self):
        vehicle=Mock();vehicle.get_velocity.return_value=NS(x=0.,y=0.,z=0.)
        world=Mock();world.tick.return_value=1
        result=emergency_stop(world,vehicle,NS(VehicleControl=lambda **kw:kw))
        self.assertFalse(result['verified'])
