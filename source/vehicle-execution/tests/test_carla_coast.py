import unittest
from vehicle_execution.execution.carla_coast import should_coast


class CoastTests(unittest.TestCase):
    def options(self, **changes):
        args=dict(acceleration=-.2,speed=1.02,target=1.,limit=1.,remaining=10.,
                  max_accel=.8,running=True,pending=False,override=False,solver='finite_candidates_optimal')
        args.update(changes)
        return args

    def test_normal_micro_overspeed_coasts(self):
        self.assertTrue(should_coast(**self.options()))

    def test_stopping_fault_cancel_and_goal_are_never_suppressed(self):
        for change in (dict(running=False),dict(pending=True),dict(override=True),
                       dict(solver='stopping'),dict(solver='failed'),dict(remaining=1.),
                       dict(target=.8),dict(target=0.),dict(speed=1.09),dict(acceleration=.2)):
            with self.subTest(change=change):
                self.assertFalse(should_coast(**self.options(**change)))

    def test_missing_and_nonfinite_inputs_fail_closed(self):
        for key in ('acceleration','speed','target','limit','remaining','max_accel'):
            for value in (None,float('nan'),float('inf')):
                self.assertFalse(should_coast(**self.options(**{key:value})))
