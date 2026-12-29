"""M0 lifecycle tests with a fake SDK; never evidence of real CARLA execution."""
import unittest
from types import SimpleNamespace as NS

from vehicle_execution.execution.carla_m0 import run_probe


class Actor:
    id = 42

    def __init__(self, world):
        self.world = world
        self.commands = []
        self.destroyed = False

    def apply_control(self, command):
        self.commands.append(command)

    def get_velocity(self):
        return NS(x=0.4 if self.commands and self.commands[-1].throttle else 0., y=0., z=0.)

    def get_transform(self):
        return NS(location=NS(x=self.world.t * .4, y=0., z=0.), rotation=NS(yaw=0.))

    def listen(self, callback):
        self.callback = callback

    def stop(self):
        pass

    def destroy(self):
        self.destroyed = True
        return True


class World:
    def __init__(self):
        self.t = 0.
        self.frame = 0
        self.sync = False
        self.occupied = False
        self.frozen = False
        self.speeding = False
        self.fail_wait = False
        self.vehicle = Actor(self)
        self.sensor = Actor(self)
        self.spawn_count = 0

    def get_settings(self):
        return NS(synchronous_mode=self.sync)

    def get_actors(self):
        return NS(filter=lambda pattern: [object()] if self.occupied else [])

    def get_snapshot(self):
        return NS(frame=self.frame, timestamp=NS(elapsed_seconds=self.t))

    def get_map(self):
        return NS(name='FakeTown', get_spawn_points=lambda: [object()])

    def get_blueprint_library(self):
        return NS(find=lambda name: name)

    def try_spawn_actor(self, *args):
        self.spawn_count += 1
        return self.vehicle

    def spawn_actor(self, *args, **kwargs):
        return self.sensor

    def wait_for_tick(self, seconds):
        if self.fail_wait:
            raise RuntimeError('TEST_WAIT_FAILURE')
        if not self.frozen:
            self.t += .1
            self.frame += 1
        if self.speeding:
            self.vehicle.get_velocity = lambda: NS(x=3., y=0., z=0.)
        return self.get_snapshot()


class Client:
    def __init__(self, world, version='0.9.15'):
        self.world = world
        self.version = version

    def get_client_version(self):
        return self.version

    def get_server_version(self):
        return self.version

    def get_world(self):
        return self.world


sdk = NS(VehicleControl=lambda **kw: NS(throttle=kw.get('throttle', 0.), **{k:v for k,v in kw.items() if k!='throttle'}), Transform=lambda: object())


class CarlaM0Tests(unittest.TestCase):
    def test_default_is_read_only(self):
        world = World()
        result = run_probe(Client(world), sdk)
        self.assertEqual(result['status'], 'observed')
        self.assertEqual(world.spawn_count, 0)
        self.assertEqual(world.vehicle.commands, [])

    def test_drive_feedback_stop_and_owned_cleanup(self):
        world = World()
        result = run_probe(Client(world), sdk, drive=True)
        self.assertEqual(result['status'], 'passed', result)
        self.assertTrue(result['stop_verified'])
        self.assertGreater(len(result['samples']), 2)
        self.assertTrue(world.vehicle.destroyed and world.sensor.destroyed)
        self.assertTrue(any(c.throttle > 0 for c in world.vehicle.commands))
        self.assertEqual(world.vehicle.commands[-1].brake, 1.)

    def test_existing_vehicle_and_sync_world_rejected_before_spawn(self):
        for field in ('occupied', 'sync'):
            with self.subTest(field=field):
                world = World()
                setattr(world, field, True)
                result = run_probe(Client(world), sdk, drive=True)
                self.assertEqual(result['status'], 'blocked')
                self.assertEqual(world.spawn_count, 0)

    def test_version_mismatch_rejected(self):
        world = World()
        result = run_probe(Client(world, '0.9.16'), sdk, drive=True)
        self.assertEqual(result['reason'], 'VERSION_MISMATCH')
        self.assertEqual(world.spawn_count, 0)

    def test_frozen_simulation_fails_and_cleans_up(self):
        world = World()
        world.frozen = True
        result = run_probe(Client(world), sdk, drive=True)
        self.assertEqual(result['status'], 'failed')
        self.assertFalse(result['stop_verified'])
        self.assertTrue(world.vehicle.destroyed and world.sensor.destroyed)

    def test_speed_limit_and_wait_failure_cannot_pass(self):
        for field in ('speeding', 'fail_wait'):
            with self.subTest(field=field):
                world = World()
                setattr(world, field, True)
                result = run_probe(Client(world), sdk, drive=True)
                self.assertEqual(result['status'], 'failed')
                self.assertTrue(world.vehicle.destroyed and world.sensor.destroyed)

    def test_collision_and_cleanup_failure_cannot_pass(self):
        for field in ('collision', 'cleanup'):
            with self.subTest(field=field):
                world = World()
                if field == 'collision':
                    world.sensor.listen = lambda callback: callback(NS(frame=1))
                else:
                    world.vehicle.destroy = lambda: False
                result = run_probe(Client(world), sdk, drive=True)
                self.assertEqual(result['status'], 'failed')

    def test_vertical_settling_cannot_count_as_driving(self):
        world = World()
        world.vehicle.get_transform = lambda: NS(location=NS(x=0.,y=0.,z=0.), rotation=NS(yaw=0.))
        world.vehicle.get_velocity = lambda: NS(x=0.,y=0.,z=.2 if world.t<1.1 else 0.)
        result = run_probe(Client(world), sdk, drive=True)
        self.assertEqual(result['status'], 'failed')
        self.assertEqual(result['reason'], 'NO_MOTION')


if __name__ == '__main__':
    unittest.main()
