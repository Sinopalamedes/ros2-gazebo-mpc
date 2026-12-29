import math
import unittest
from dataclasses import replace

from vehicle_execution.control import Config, State, advance
from route_fixtures import plan


class ModelTests(unittest.TestCase):
    def test_static_straight_circle_brake_and_step_sensitivity(self):
        cfg = Config()
        self.assertEqual(advance(State(), 0, 0, cfg), State())
        state = State(speed_mps=0.5)
        for _ in range(20):
            state = advance(state, 0, 0, cfg)
        self.assertAlmostEqual(state.x_m, 1.0)
        self.assertEqual(state.y_m, 0)
        states = []
        for dt in (0.1, 0.05):
            circle_cfg = replace(cfg, dt=dt)
            circle = State(speed_mps=0.5)
            for _ in range(round(2/dt)):
                circle = advance(circle, 0, 0.3, circle_cfg)
            self.assertAlmostEqual(circle.yaw_rad, math.tan(0.3), places=8)
            states.append(circle)
        self.assertLess(math.hypot(states[0].x_m-states[1].x_m, states[0].y_m-states[1].y_m), 0.001)
        for _ in range(20):
            state = advance(state, -cfg.max_accel, 0, cfg)
        self.assertEqual(state.speed_mps, 0)

    def test_quarter_circle_geometry(self):
        path = plan(State(), (3, 3), Config())
        self.assertAlmostEqual(path[-1][0], 3)
        self.assertAlmostEqual(path[-1][1], 3)
        for x, y in path:
            self.assertAlmostEqual(math.hypot(x, y-3), 3)


if __name__ == "__main__":
    unittest.main()
