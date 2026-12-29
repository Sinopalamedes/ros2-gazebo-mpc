import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from vehicle_execution.control import Config,State,create_controller
from vehicle_execution.control_contract import validate_desired_speed,load_routes,load_route_document
from vehicle_execution.execution import Execution


class DesiredSpeedTests(unittest.TestCase):
    def test_invalid_values_are_rejected_before_action_creation(self):
        engine=Execution()
        for value in (0,-1,True,float('nan'),float('inf'),101,'0.5'):
            with self.assertRaises(ValueError):
                engine.follow_path('bad',engine.episode_id,'S',[[0,0],[12,0]],desired_speed_mps=value)
            self.assertIsNone(engine.active)
        self.assertIsNone(validate_desired_speed(None))

    def test_task_speed_is_idempotent_and_conflicting_speed_is_rejected(self):
        engine=Execution();args=('r',engine.episode_id,'S',[[0,0],[12,0]])
        first=engine.follow_path(*args,desired_speed_mps=.5)
        self.assertEqual(first,engine.follow_path(*args,desired_speed_mps=.5))
        with self.assertRaisesRegex(ValueError,'REQUEST_CONFLICT'):
            engine.follow_path(*args,desired_speed_mps=.6)
        row=engine.step()
        self.assertEqual(row['diagnostic']['desired_speed_mps'],.5)
        self.assertEqual(engine.config.max_speed,1)
        retried=engine.request_replan('retry',engine.episode_id,first['action_id'])
        self.assertEqual(engine.actions[retried['action_id']]['desired_speed_mps'],.5)

    def test_goal_global_and_task_limits_are_separate(self):
        fn=create_controller('baseline',{'reference_mode':'arc_length'})
        a,_,d=fn(State(),[[0,0],[12,0]],0,Config(),desired_speed_mps=.2)
        self.assertGreater(a,0)
        self.assertAlmostEqual(d['target_speed_mps'],.2)
        self.assertEqual(d['speed_limit_reasons'],['desired_speed'])
        d=fn(State(),[[0,0],[12,0]],0,Config(),desired_speed_mps=2)[2]
        self.assertEqual(d['target_speed_mps'],1)
        self.assertEqual(d['desired_speed_mps'],2)
        self.assertEqual(d['speed_limit_reasons'],['global_limit'])
        d=fn(State(x_m=11.99),[[0,0],[12,0]],0,Config(),desired_speed_mps=.5)[2]
        self.assertEqual(d['target_speed_mps'],0)
        self.assertIn('goal_braking',d['speed_limit_reasons'])

    def test_route_metadata_is_optional_and_validated(self):
        with tempfile.TemporaryDirectory() as tmp:
            file=Path(tmp)/'routes.json';geometry={'S':[[0,0],[12,0]]}
            file.write_text(json.dumps(dict(frame_id='world',routes=geometry,desired_speeds_mps={'S':.5})))
            routes,speeds=load_route_document(file)
            self.assertEqual(speeds,{'S':.5});self.assertEqual(load_routes(file),routes)
            for metadata in ({'other':.5},{'S':None},{'S':0}):
                file.write_text(json.dumps(dict(frame_id='world',routes=geometry,desired_speeds_mps=metadata)))
                with self.assertRaises(ValueError):load_routes(file)

    def test_stanley_keeps_shared_longitudinal_requested_speed(self):
        from vehicle_execution.control import create_controller
        engine=Execution();engine.controller_name='stanley';engine.controller=create_controller('stanley')
        result=engine.follow_path('s',engine.episode_id,'S',[[0,0],[12,0]],desired_speed_mps=.35)
        self.assertEqual(engine.actions[result['action_id']]['desired_speed_mps'],.35)

    def test_unsupported_controller_is_rejected_without_motion(self):
        engine=Execution();engine.controller_name='qp'
        with self.assertRaisesRegex(ValueError,'DESIRED_SPEED_REQUIRES'):
            engine.follow_path('q',engine.episode_id,'S',[[0,0],[12,0]],desired_speed_mps=.5)
        engine.controller_name='baseline';engine.controller=SimpleNamespace(supports_desired_speed=False)
        with self.assertRaisesRegex(ValueError,'DESIRED_SPEED_REQUIRES'):
            engine.follow_path('n',engine.episode_id,'S',[[0,0],[12,0]],desired_speed_mps=.5)
        self.assertFalse(engine.actions)
