from dataclasses import asdict
import math
import unittest

from vehicle_execution.control_contract import decode_object, validate_control, validate_request, validate_response, control_budget
from vehicle_execution.control import Config, State
from vehicle_execution.execution import Execution
from route_fixtures import make_routes
from vehicle_execution.control_contract import validated_state


class ControlBoundaryTests(unittest.TestCase):
    def test_shutdown_rejects_new_requests_and_interrupts_replan_wait(self):
        import threading
        import time
        from vehicle_execution.execution.api import Facade
        engine = Execution(routes=make_routes())
        engine.backend = 'external'
        action = engine.navigate_to('r', engine.episode_id, 'A')
        facade = Facade(engine)
        errors = []
        def waiting():
            try:
                facade.call('request_replan', dict(request_id='replan', episode_id=engine.episode_id, action_id=action['action_id']))
            except ValueError as error:
                errors.append(str(error))
        thread = threading.Thread(target=waiting)
        thread.start()
        deadline = time.monotonic()+1
        while time.monotonic()<deadline:
            with facade.condition:
                if facade.inflight:
                    break
            time.sleep(0.005)
        facade.close()
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive())
        self.assertTrue(errors and 'shutting down' in errors[0])
        with self.assertRaises(ValueError):
            facade.call('navigate_to', dict(request_id='new', episode_id=engine.episode_id, point_id='B'))

    def request(self):
        return dict(request_id='r', stamp=1, state=asdict(State()), path=[[0, 0], [5, 0]],
                    previous_steer=0.0, config=asdict(Config()), expires_monotonic_s=10.0)

    def test_decode_rejects_malformed_nonobject_and_nonfinite(self):
        for value in ('{bad', '[]', 'null', '{"a":NaN}', '{"a":Infinity}'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                decode_object(value)

    def test_request_bounds_reject_invalid_inputs(self):
        for field, value in [('stamp', 0), ('stamp', True), ('path', []), ('path', [[math.nan, 0]]),
                             ('previous_steer', math.inf), ('path', [[0, 0]] * 2049)]:
            request = self.request()
            request[field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                validate_request(request)
        self.assertEqual(validate_request(self.request()), Config())

    def test_control_rejects_nonfinite_out_of_range_and_bad_diagnostic(self):
        for acceleration, steer, diagnostic in [(math.nan, 0, {}), (0, math.inf, {}), (2, 0, {}),
                                                 (0, 0.6, {}), (0, 0, []), (0, 0, {'cost': math.inf}),
                                                 (0, 0, {'solve_duration_s': -1})]:
            with self.subTest(value=(acceleration, steer)), self.assertRaises(ValueError):
                validate_control(acceleration, steer, diagnostic, Config())

    def test_response_identity_and_stamp_must_both_match(self):
        result = dict(request_id='r', stamp=1, acceleration=0, steer=0, diagnostic={})
        self.assertEqual(validate_response(result, 'r', 1, Config())[:2], (0, 0))
        for identity, stamp in [('old', 1), ('r', 2)]:
            with self.assertRaises(ValueError):
                validate_response(result, identity, stamp, Config())
        result['stamp'] = True
        with self.assertRaises(ValueError):
            validate_response(result, 'r', 1, Config())

    def test_invalid_controller_cannot_contaminate_state(self):
        for value in (math.nan, math.inf, 2.0):
            engine = Execution(routes=make_routes())
            action = engine.navigate_to('r', engine.episode_id, 'A')
            engine.controller = lambda *args: (value, 0, {})
            row = engine.step()
            self.assertTrue(all(math.isfinite(v) for v in asdict(engine.state).values()))
            self.assertEqual(row['diagnostic']['solver_status'], 'failed')
            for _ in range(10):
                engine.step()
            self.assertEqual(engine.get_action(engine.episode_id, action['action_id'])['state'], 'failed')

    def test_budget_is_below_default_cycle(self):
        self.assertAlmostEqual(control_budget(Config()), 0.08)

    def test_observation_validated_before_use(self):
        args = ['world', 'rear_axle', 2, (1, 2, 0.2), (0, 0, 0, 1), (0.3, 0.4, 0), 1]
        state = validated_state(*args)
        self.assertAlmostEqual(state.speed_mps, 0.5)
        for index, value in [(0, 'other'), (2, 1), (2, 0), (3, (math.nan, 0, 0)),
                             (4, (0, 0, 0, 0)), (5, (math.inf, 0, 0))]:
            bad = list(args)
            bad[index] = value
            with self.subTest(index=index), self.assertRaises(ValueError):
                validated_state(*bad)
