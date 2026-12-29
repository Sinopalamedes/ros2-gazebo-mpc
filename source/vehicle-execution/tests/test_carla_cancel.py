import unittest
from unittest.mock import Mock
from vehicle_execution.execution.carla_tracking import request_cancel

class CarlaCancelTests(unittest.TestCase):
    def test_cancel_is_once_and_uses_bound_identity(self):
        engine=Mock();engine.episode_id='episode'
        self.assertFalse(request_cancel(engine,'action',lambda:False,False))
        engine.cancel_action.assert_not_called()
        self.assertTrue(request_cancel(engine,'action',lambda:True,False))
        engine.cancel_action.assert_called_once_with('console-cancel','episode','action')
        self.assertTrue(request_cancel(engine,'action',lambda:True,True))
        self.assertEqual(engine.cancel_action.call_count,1)
