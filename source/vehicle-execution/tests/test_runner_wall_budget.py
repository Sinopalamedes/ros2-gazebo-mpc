import unittest
from vehicle_execution.execution.wall_budget import RunnerWallBudget


class RunnerWallBudgetTests(unittest.TestCase):
    def test_service_idle_does_not_consume_action_budget(self):
        budget = RunnerWallBudget(True, 0.)
        self.assertFalse(budget.expired(500., None))
        self.assertFalse(budget.expired(501., 'first'))
        self.assertFalse(budget.expired(680., 'first'))
        self.assertTrue(budget.expired(682., 'first'))
        self.assertTrue(budget.expired(683., 'first'))

    def test_next_action_has_independent_finite_budget(self):
        budget = RunnerWallBudget(True, 0.)
        self.assertFalse(budget.expired(10., 'first'))
        self.assertFalse(budget.expired(20., None))
        self.assertFalse(budget.expired(1000., 'second'))
        self.assertTrue(budget.expired(1181., 'second'))

    def test_standalone_keeps_original_total_budget(self):
        budget = RunnerWallBudget(False, 10.)
        self.assertFalse(budget.expired(190., None))
        self.assertTrue(budget.expired(191., None))
        self.assertTrue(budget.expired(192., 'first'))
