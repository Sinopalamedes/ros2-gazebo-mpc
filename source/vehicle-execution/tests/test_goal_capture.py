import unittest
from vehicle_execution.control import Config,State
from vehicle_execution.execution import Execution


class GoalCaptureTests(unittest.TestCase):
    def test_inner_brake_radius_and_outer_verification_are_distinct(self):
        engine=Execution(config=Config(position_tolerance=.05),goal_brake_radius_m=.03)
        engine.controller=lambda *args:(.2,0.,{})
        action=engine.follow_path('r',engine.episode_id,'goal',[[0,0],[1,0]])
        row=engine.step(State(.96,0,0,.1),.1)
        self.assertFalse(row['diagnostic']['supervisory_brake_override'])
        row=engine.step(State(.975,0,0,.01),.2)
        self.assertTrue(row['diagnostic']['supervisory_brake_override'])
        for i in range(3,10):engine.step(State(.966,0,0,0),i*.1)
        self.assertEqual(engine.get_action(engine.episode_id,action['action_id'])['state'],'succeeded')

    def test_radius_cannot_exceed_verified_tolerance(self):
        with self.assertRaises(ValueError):Execution(config=Config(position_tolerance=.05),goal_brake_radius_m=.06)
