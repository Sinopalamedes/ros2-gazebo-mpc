import unittest
from feedback_agent.planning.carla_corridor import corridor_plan


class CorridorTests(unittest.TestCase):
    def points(self):return [[i*.5,0.] for i in range(81)]

    def test_clear_global_local_identity(self):
        result=corridor_plan(self.points(),[],map_identity='test-map')
        self.assertEqual(result['decision'],'FOLLOW_GLOBAL_ROUTE')
        self.assertEqual(result['local_plan']['global_route_sha256'],result['global_route_sha256'])
        self.assertEqual(result['local_plan']['guide_deviation_max_m'],0.)

    def test_known_box_detour_and_impassable_stop(self):
        result=corridor_plan(self.points(),[dict(x=20.,y=0.,size=1.)],map_identity='test-map')
        self.assertEqual(result['decision'],'DETOUR_STATIC_OBSTACLE')
        self.assertGreater(result['local_plan']['guide_deviation_max_m'],1.)
        self.assertLessEqual(result['local_plan']['guide_deviation_max_m'],2.2)
        blocked=corridor_plan(self.points(),[dict(x=20.,y=0.,size=8.)],map_identity='test-map')
        self.assertEqual(blocked['decision'],'STOP_NO_FEASIBLE_PATH')
        self.assertFalse(blocked['execution_ready'])

    def test_policy_can_choose_stop(self):
        result=corridor_plan(self.points(),[dict(x=20.,y=0.,size=1.)],map_identity='test-map',policy='stop')
        self.assertEqual(result['decision'],'STOP_BLOCKED_GLOBAL_ROUTE')
