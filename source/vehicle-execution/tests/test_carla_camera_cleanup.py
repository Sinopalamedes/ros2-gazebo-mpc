import unittest
from unittest.mock import Mock
try:
    from vehicle_execution.observability.carla_camera import CameraWorld,CameraClient
except ImportError:
    CameraWorld=None


@unittest.skipIf(CameraWorld is None,'camera Pillow dependency unavailable')
class CameraCleanupTests(unittest.TestCase):
    def test_prepared_world_is_not_replaced_by_cached_client_world(self):
        from unittest.mock import patch
        client=Mock();prepared=Mock();sdk=Mock();directory=Mock()
        with patch('vehicle_execution.observability.carla_camera.CameraWorld') as wrapper:
            CameraClient(client,sdk,directory,world=prepared)
            client.get_world.assert_not_called()
            wrapper.assert_called_once_with(prepared,sdk,directory)
            self.assertIs(wrapper.call_args.args[0],prepared)
    def test_stop_exception_does_not_skip_destroy_or_worker_shutdown(self):
        obj=object.__new__(CameraWorld);obj.camera=Mock();obj.camera.is_alive=True
        obj.camera.stop.side_effect=RuntimeError('stop failed');obj.camera.destroy.return_value=True
        obj.done=Mock();obj.worker=Mock();obj.worker.is_alive.return_value=False;obj.errors=[]
        obj.close()
        obj.camera.destroy.assert_called_once();obj.done.set.assert_called_once();obj.worker.join.assert_called_once()
        self.assertTrue(obj.errors)
