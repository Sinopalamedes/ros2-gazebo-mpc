import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from feedback_agent.demo.runtime import Runtime


class ConfigurationTests(unittest.TestCase):
    def test_controller_change_restarts_before_plan_and_binds_draft(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);calls=[]
            r.stop_provider=lambda:calls.append(('stop',r.controller))
            def connect(**kwargs):
                calls.append(('connect',r.controller));r.info=dict(identity=dict(run_id='new',episode_id='new'))
            r.connect=connect;r.plan_navigation=lambda args:calls.append(('plan',args['configuration']['resolved']['controller']))
            try:
                r.prepare_navigation(dict(world='empty',controller='stanley',start_mode='current',goal_mode='custom',goal=[3,0]))
                self.assertEqual(calls,[('stop','baseline'),('connect','stanley'),('plan','stanley')])
            finally:r.monitor=None;r.close()

    def runtime(self,root):
        r=Runtime(root,headless=True);r.connected=True;r.world='empty';r.safe=True
        r.info=dict(identity=dict(run_id='old',episode_id='old'))
        r.config=dict(stop_speed=.05,max_speed=1.)
        r.inputs=dict(vehicle=json.loads((Path(__file__).resolve().parents[1]/'examples/maps/preview-vehicle.json').read_text(encoding='utf-8')))
        r.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=dict(vehicle_state=dict(x_m=0.,y_m=0.,yaw_rad=0.,speed_mps=0.))))
        return r

    def test_algorithm_and_goal_changes_reuse_current_instance(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);calls=[]
            r.stop_provider=lambda:calls.append('stop')
            r.connect=lambda **kw:calls.append(('connect',kw))
            r.plan_navigation=lambda args:calls.append(('plan',args))
            try:
                r.prepare_navigation(dict(world='empty',scope='runtime',start_mode='current',goal_mode='custom',goal=[7,2],selection=dict(global_planner='dijkstra')))
                self.assertEqual([c[0] for c in calls],['plan'])
                self.assertFalse(calls[0][1]['configuration']['reset_performed'])
            finally:r.monitor=None;r.close()

    def test_scene_switch_prepares_instance_before_planning(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);calls=[]
            r.stop_provider=lambda:calls.append('stop')
            def connect(**kwargs):
                calls.append(('connect',kwargs));r.info=dict(identity=dict(run_id='new',episode_id='new'));r.world=kwargs['world']
            r.connect=connect;r.plan_navigation=lambda args:calls.append(('plan',args))
            try:
                r.prepare_navigation(dict(world='route-obstacle',scope='runtime',start_mode='scene',goal_mode='custom',goal=[8,3],selection={}))
                self.assertEqual(calls[0],'stop');self.assertEqual(calls[1][0],'connect');self.assertEqual(calls[2][0],'plan')
                self.assertEqual(calls[1][1]['start_pose'],[0.,0.,0.])
                self.assertTrue(calls[2][1]['configuration']['reset_performed'])
            finally:r.monitor=None;r.close()

    def test_invalid_start_rejected_before_provider_is_destroyed(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);calls=[];r.stop_provider=lambda:calls.append('stop')
            try:
                with self.assertRaises(ValueError):
                    r.prepare_navigation(dict(world='route-obstacle',scope='runtime',start_mode='custom',start=[1000,0,0],goal_mode='custom',goal=[8,3],selection={}))
                self.assertEqual(calls,[])
            finally:r.monitor=None;r.close()

    def test_custom_start_and_explicit_restart_require_reset(self):
        from feedback_agent.demo.configuration import preflight,needs_reset
        with TemporaryDirectory() as root:
            r=self.runtime(root)
            try:
                obs=r.monitor.snapshot()['observation']
                spec=preflight(dict(world='empty',start_mode='custom',start=[1.,0.,.2],goal_mode='custom',goal=[7,2]),
                    current_world='empty',observation=obs,vehicle=r.inputs['vehicle'])
                self.assertEqual(needs_reset(spec,'empty',obs,True),'START_CHANGED')
                self.assertEqual(needs_reset(spec,'empty',obs,True,True),'USER_RESTART')
            finally:r.monitor=None;r.close()

    def test_moving_vehicle_rejects_configuration_without_reset(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);r.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=dict(vehicle_state=dict(speed_mps=.3))))
            calls=[];r.stop_provider=lambda:calls.append('stop')
            try:
                with self.assertRaisesRegex(ValueError,'STOPPED'):
                    r.prepare_navigation(dict(world='route-obstacle'))
                self.assertEqual(calls,[])
            finally:r.monitor=None;r.close()

    def test_restarted_p2_reconnects_living_provider_before_reset_decision(self):
        with TemporaryDirectory() as root:
            r=self.runtime(root);r.connected=False;calls=[];r.owned_alive=lambda info:True
            def connect(**kwargs):calls.append('inspect');r.connected=True
            r.connect=connect;r.stop_provider=lambda:calls.append('destroy')
            r.plan_navigation=lambda args:calls.append('plan')
            try:
                r.prepare_navigation(dict(world='empty',scope='runtime',start_mode='current',goal_mode='custom',goal=[7,2]))
                self.assertEqual(calls,['inspect','plan'])
            finally:r.monitor=None;r.close()
