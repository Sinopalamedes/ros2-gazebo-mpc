"""Constrained MPC numerical, input-boundary and failure regressions."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

AVAILABLE = all(importlib.util.find_spec(name) for name in ('numpy', 'scipy', 'osqp'))


@unittest.skipUnless(AVAILABLE, 'Requires optional QP dependencies; use .venv-control')
class QpMpcTests(unittest.TestCase):
    def test_configured_speed_weights_are_bounded_and_fixed_custom_settings_remain_fixed(self):
        from vehicle_execution.control import Config, create_controller
        from vehicle_execution.control.qp_mpc import QpSettings
        settings = QpSettings()
        self.assertEqual(settings.position_heading_weights(Config(max_speed=.3)), (20, 3))
        self.assertEqual(settings.position_heading_weights(Config(max_speed=.6)), (28, 1.5))
        middle = settings.position_heading_weights(Config(max_speed=.45))
        self.assertAlmostEqual(middle[0], 24)
        self.assertAlmostEqual(middle[1], 2.25)
        fixed = create_controller('qp', dict(position_weight=4, heading_weight=3))
        self.assertEqual(fixed.settings.position_heading_weights(Config()), (4,3))
    def test_recovery_improves_against_previous_qp_profile_without_relaxing_constraints(self):
        import numpy as np
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc, QpSettings
        from vehicle_execution.control.metrics import project_path
        from vehicle_execution.execution import Execution
        for sign in (-1, 1):
            errors = []
            for settings in (QpSettings(position_weight=4, heading_weight=3, speed_scheduling=0), QpSettings()):
                engine = Execution(config=Config(max_speed=.3))
                engine.state = State(y_m=sign*.25, yaw_rad=sign*.08)
                engine.controller = QpMpc(settings)
                engine.follow_path('recovery', engine.episode_id, 'test', [[0, 0], [5, 0]])
                samples = []
                for _ in range(100):
                    row = engine.step()
                    samples.append(project_path(engine.state.x_m, engine.state.y_m, [[0, 0], [5, 0]])[1])
                    self.assertLessEqual(abs(row['control']['steer_rad']), engine.config.max_steer)
                    self.assertLessEqual(abs(row['control']['acceleration_mps2']), engine.config.max_accel)
                errors.append(float(np.sqrt(np.mean(np.square(samples)))))
            self.assertLess(errors[1], .8*errors[0])

    def test_cli_rerun_preserves_qp_backend_and_effective_settings(self):
        import json
        import os
        import subprocess
        import tempfile
        root = Path(__file__).resolve().parents[1]
        environment = os.environ.copy()
        environment['PYTHONPATH'] = str(root/'src')
        with tempfile.TemporaryDirectory() as directory:
            route = Path(directory)/'route.json'
            route.write_text(json.dumps(dict(frame_id='world', routes={'demo': [[0,0],[2,0]]})))
            settings = Path(directory)/'settings.json'
            settings.write_text(json.dumps(dict(position_weight=5.5, stopping_margin_m=0.12)))
            first = subprocess.run([sys.executable,'-m','vehicle_execution','run','--routes',str(route),
                '--target','demo','--controller','qp','--controller-config',str(settings),'--output',directory],
                env=environment,check=True,capture_output=True,text=True)
            original = json.loads(first.stdout)
            manifest = json.loads((Path(original['run_dir'])/'manifest.json').read_text())
            settings.unlink()
            repeated = subprocess.run([sys.executable,'-m','vehicle_execution','rerun','--run-dir',
                original['run_dir'],'--output',directory],env=environment,check=True,capture_output=True,text=True)
            result = json.loads(repeated.stdout)
            replayed = json.loads((Path(result['run_dir'])/'manifest.json').read_text())
            self.assertEqual(replayed['controller_backend'],'qp')
            self.assertEqual(replayed['controller_settings'],manifest['controller_settings'])
            self.assertEqual(replayed['controller_settings']['position_weight'],5.5)
            self.assertEqual(result['status']['state'],'succeeded')
            self.assertLess(result['final_position_delta_m'],1e-5)

    def test_reused_workspace_matches_cold_solver_after_rotation_and_translation(self):
        import numpy as np
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        cfg, reused = Config(), QpMpc()
        reused(State(), [[0, 0], [5, 0]], 0, cfg)
        angle = 0.4
        path = [[2+math.cos(angle)*x-math.sin(angle)*y,
                 3+math.sin(angle)*x+math.cos(angle)*y] for x, y in ((0, 0), (2, 0.2), (4, 1))]
        state = State(2, 3, angle, 0.6)
        warm = reused(state, path, 0.05, cfg)
        cold = QpMpc()(state, path, 0.05, cfg)
        np.testing.assert_allclose(warm[:2], cold[:2], atol=1e-4)
        self.assertEqual(warm[2]['qp_workspace_reused'], 1)
        self.assertLessEqual(warm[2]['constraint_violation'], reused.settings.constraint_tolerance)

    def test_workspace_invalidates_when_model_or_horizon_changes(self):
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        controller = QpMpc()
        controller(State(), [[0, 0], [5, 0]], 0, Config())
        cfg = Config(horizon=12, wheelbase=1.2, max_speed=0.8)
        result = controller(State(speed_mps=0.2), [[0, 0], [5, 0]], 0, cfg)
        self.assertEqual(result[2]['qp_workspace_reused'], 0)
        self.assertEqual(controller.last_prediction.shape, (13, 4))
        self.assertEqual(controller.last_controls.shape, (12, 2))

    def test_service_braking_reference_preserves_actuation_limits_and_slows_earlier(self):
        import numpy as np
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.trajectory import PathReference
        cfg = Config()
        reference = PathReference([[0, 0], [1, 0]])
        nominal, _, _ = reference.horizon(State(speed_mps=0.8), cfg)
        conservative, inputs, _ = reference.horizon(State(speed_mps=0.8), cfg, 0.5, 0.1, 0.15)
        self.assertLess(np.sum(conservative[:, 3]), np.sum(nominal[:, 3]))
        self.assertTrue(np.all(abs(inputs[:, 0]) <= cfg.max_accel + 1e-9))

    def test_linearization_matches_nonlinear_model_and_finite_difference(self):
        import numpy as np
        from vehicle_execution.control.model import Config
        from vehicle_execution.control.qp_mpc import linearized_model
        cfg = Config()
        state, inputs = np.array([1, 2, 0.4, 0.7]), np.array([0.2, 0.3])
        a, b, c = linearized_model(state, inputs, cfg)
        def step(z, u):
            return np.array([z[0]+z[3]*math.cos(z[2])*cfg.dt,
                             z[1]+z[3]*math.sin(z[2])*cfg.dt,
                             z[2]+z[3]*math.tan(u[1])*cfg.dt/cfg.wheelbase,
                             z[3]+u[0]*cfg.dt])
        np.testing.assert_allclose(a @ state + b @ inputs + c, step(state, inputs), atol=1e-12)
        epsilon = 1e-6
        for index in range(4):
            delta = np.eye(4)[index] * epsilon
            np.testing.assert_allclose(a[:, index], (step(state+delta, inputs)-step(state-delta, inputs))/(2*epsilon), atol=1e-8)
        for index in range(2):
            delta = np.eye(2)[index] * epsilon
            np.testing.assert_allclose(b[:, index], (step(state, inputs+delta)-step(state, inputs-delta))/(2*epsilon), atol=1e-8)

    def test_nonuniform_reference_projection_and_interpolation(self):
        import numpy as np
        from vehicle_execution.control.trajectory import PathReference
        reference = PathReference([[0, 0], [0.01, 0], [1.9, 0], [2, 0]])
        station, error = reference.project(0.5, 0.2)
        self.assertAlmostEqual(station, 0.5)
        self.assertAlmostEqual(error, 0.2)
        np.testing.assert_allclose(reference.sample(0.5), [0.5, 0, 0], atol=1e-12)

    def test_sequence_respects_speed_input_and_rate_constraints(self):
        import numpy as np
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        cfg, controller = Config(), QpMpc()
        result = controller(State(speed_mps=0.7), [[0, 0], [2, 0], [5, 1]], 0.1, cfg)
        controls = controller.last_controls
        tolerance = controller.settings.constraint_tolerance
        self.assertTrue(np.all(abs(controls[:, 0]) <= cfg.max_accel + tolerance))
        self.assertTrue(np.all(abs(controls[:, 1]) <= cfg.max_steer + tolerance))
        self.assertTrue(np.all(abs(np.diff(np.r_[0.1, controls[:, 1]])) <= cfg.steer_rate*cfg.dt + tolerance))
        self.assertTrue(np.all(controller.last_prediction[1:, 3] >= -tolerance))
        self.assertTrue(np.all(controller.last_prediction[1:, 3] <= cfg.max_speed + tolerance))
        self.assertEqual(result[2]['solver_status'], 'solved')
        self.assertLessEqual(result[2]['constraint_violation'], tolerance)
        self.assertGreater(np.ptp(controls[:, 0]), 0.01)  # Optimizes a sequence, not one constant candidate.

    def test_straight_symmetry_and_positive_acceleration(self):
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        acceleration, steer, _ = QpMpc()(State(), [[0, 0], [5, 0]], 0, Config())
        self.assertGreater(acceleration, 0)
        self.assertAlmostEqual(steer, 0, places=6)

    def test_infeasible_problem_is_rejected_without_reusing_controls(self):
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        controller = QpMpc()
        controller(State(), [[0, 0], [5, 0]], 0, Config())
        with self.assertRaisesRegex(ValueError, 'INFEASIBLE'):
            controller(State(speed_mps=1.5), [[0, 0], [5, 0]], 0, Config())
        self.assertIsNone(controller.previous_controls)
        self.assertIsNone(controller.last_controls)

    def test_unsolved_nonfinite_and_violating_solutions_never_return_commands(self):
        import numpy as np
        from vehicle_execution.control import Config, State
        from vehicle_execution.control.qp_mpc import QpMpc
        cfg = Config()
        size = 4*(cfg.horizon+1)+2*cfg.horizon
        for code, status, vector, expected in [(7, 'maximum iterations reached', None, 'ITERATIONS'),
                                              (8, 'run time limit reached', None, 'TIME'),
                                              (2, 'solved inaccurate', None, 'INACCURATE'),
                                              (1, 'solved', np.full(size, np.nan), 'NONFINITE'),
                                              (1, 'solved', np.full(size, 999), 'CONSTRAINT')]:
            with self.subTest(status=status, expected=expected), patch('vehicle_execution.control.qp_mpc.osqp.OSQP') as factory:
                factory.return_value.solve.return_value = SimpleNamespace(
                    info=SimpleNamespace(status_val=code, status=status), x=vector)
                with self.assertRaisesRegex(ValueError, expected):
                    QpMpc()(State(), [[0, 0], [5, 0]], 0, cfg)

    def test_invalid_settings_path_and_controller_selection(self):
        from vehicle_execution.control import Config, State, create_controller
        from vehicle_execution.control.qp_mpc import QpMpc, QpSettings
        for value in (0, -1, math.nan):
            with self.assertRaises(ValueError):
                QpSettings(position_weight=value)
        with self.assertRaises(ValueError):
            QpMpc()(State(), [], 0, Config())
        with self.assertRaises(ValueError):
            create_controller('unknown')

    def test_qp_failure_flows_through_execution_supervision(self):
        from vehicle_execution.control import State
        from vehicle_execution.execution import Execution
        from vehicle_execution.control.qp_mpc import QpMpc
        engine = Execution()
        action = engine.follow_path('qp-fault', engine.episode_id, 'test', [[0, 0], [5, 0]])
        engine.controller = QpMpc()
        row = engine.step(State(speed_mps=1.5), 0.1)
        self.assertEqual(row['diagnostic']['solver_status'], 'failed')
        self.assertLess(row['control']['acceleration_mps2'], 0)
        self.assertIn('INFEASIBLE', row['diagnostic']['controller_error'])
        for stamp in (0.2, 0.8):
            engine.step(State(), stamp)
        self.assertEqual(engine.get_action(engine.episode_id, action['action_id'])['reason_code'], 'SOLVER_FAILED')
