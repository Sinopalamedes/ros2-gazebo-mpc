import unittest
from vehicle_execution.control import Config,State
from vehicle_execution.execution import Execution


class ArcProgressTests(unittest.TestCase):
    def test_route_progress_can_increase_radial_goal_distance(self):
        engine=Execution(config=Config(no_progress=1.),progress_mode='route_arc')
        engine.controller=lambda *args:(0.,0.,{})
        action=engine.follow_path('r',engine.episode_id,'g',[[0,0],[5,0],[5,5],[0,5]])
        for i in range(1,6):engine.step(State(i,0,0,.5),i*.5)
        current=engine.get_action(engine.episode_id,action['action_id'])
        self.assertEqual(current['state'],'running')
        self.assertGreater(current['progress'],.3)

    def test_stationary_still_fails(self):
        engine=Execution(config=Config(no_progress=1.),progress_mode='route_arc')
        engine.controller=lambda *args:(0.,0.,{})
        action=engine.follow_path('r',engine.episode_id,'g',[[0,0],[5,0]])
        for i in range(1,20):engine.step(State(),i*.1)
        self.assertEqual(engine.get_action(engine.episode_id,action['action_id'])['reason_code'],'NO_PROGRESS')
