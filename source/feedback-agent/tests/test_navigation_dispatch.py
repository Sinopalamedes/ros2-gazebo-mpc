from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import unittest

from feedback_agent.demo.runtime import Runtime
from feedback_agent.demo.provider import ProviderHooks
from feedback_agent.demo.joint import scenario,geometry_from_urdf,P1_SOURCE


class NavigationDispatchTests(unittest.TestCase):
    def test_provider_does_not_wait_forever_after_owned_launch_exits(self):
        hooks=ProviderHooks(gui=False)
        hooks.launch=SimpleNamespace(poll=lambda:3,returncode=3)
        result=hooks.execute(None,None)
        self.assertEqual(result['state'],'host_failed')
        self.assertEqual(result['reason'],'P1_LAUNCH_EXITED')
        self.assertEqual(result['launch_exit'],3)
        self.assertFalse(result['stop_verified'])

    def setup_runtime(self,directory):
        runtime=Runtime(directory,headless=True)
        state=dict(x_m=1.,y_m=.2,yaw_rad=.1,speed_mps=0.)
        observation=dict(observation_id='actual-1',vehicle_state=state)
        runtime.connected=True;runtime.info=dict(identity=dict(run_id='same',episode_id='ep'))
        runtime.inputs=dict(map=scenario('curve'),vehicle=geometry_from_urdf(
            P1_SOURCE.parent/'description/vehicle.urdf',SimpleNamespace(wheelbase=1.,max_steer=.5)))
        runtime.config=dict(stop_speed=.01)
        runtime.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=observation))
        return runtime,state

    def close(self,runtime):
        runtime.monitor=None
        runtime.close()

    def test_live_start_comes_from_observation_without_reset(self):
        with TemporaryDirectory() as directory:
            runtime,state=self.setup_runtime(directory)
            try:
                runtime.plan_navigation(dict(scope='runtime',use_current_start=True,start=[100.,100.,3.],goal=[7.,2.]))
                self.assertEqual(runtime.navigation['start_pose'],[1.,.2,.1])
                self.assertEqual(runtime.navigation['start_source'],'P1_observation')
                self.assertEqual(runtime.navigation['start_observation_id'],'actual-1')
                self.assertTrue(runtime.snapshot()['navigation_dispatch']['ready'])
                self.assertEqual(state,dict(x_m=1.,y_m=.2,yaw_rad=.1,speed_mps=0.))
                self.assertTrue(runtime.jobs.empty())
            finally:self.close(runtime)

    def test_long_navigation_requests_stay_inside_verified_low_speed_scope(self):
        with TemporaryDirectory() as directory:
            runtime,state=self.setup_runtime(directory)
            try:
                runtime.plan_navigation(dict(scope='runtime',use_current_start=True,goal=[7.,2.]))
                self.assertEqual(runtime.navigation['desired_speed_mps'],.5)
                runtime.config['max_speed']=.3
                runtime.plan_navigation(dict(scope='runtime',use_current_start=True,goal=[7.,2.]))
                self.assertEqual(runtime.navigation['desired_speed_mps'],.3)
            finally:self.close(runtime)

    def test_manual_start_preview_reports_and_rejects_mismatch(self):
        with TemporaryDirectory() as directory:
            runtime,state=self.setup_runtime(directory)
            try:
                runtime.plan_navigation(dict(scope='runtime',start=[0.,0.,0.],goal=[7.,2.]))
                self.assertEqual(runtime.navigation['status'],'found')
                readiness=runtime.snapshot()['navigation_dispatch']
                self.assertFalse(readiness['ready']);self.assertEqual(readiness['code'],'NAVIGATION_START_CHANGED_REPLAN')
                self.assertGreater(readiness['position_error_m'],1.)
                with self.assertRaisesRegex(ValueError,'NAVIGATION_START_CHANGED'):
                    runtime.command('navigation_start',dict(plan_id=runtime.navigation['plan_id']))
                self.assertTrue(runtime.jobs.empty())
            finally:self.close(runtime)

    def test_vehicle_move_invalidates_ready_plan(self):
        with TemporaryDirectory() as directory:
            runtime,state=self.setup_runtime(directory)
            try:
                runtime.plan_navigation(dict(use_current_start=True,goal=[7.,2.]))
                self.assertTrue(runtime.navigation_readiness()['ready'])
                state['x_m']+=.5
                self.assertEqual(runtime.navigation_readiness()['code'],'NAVIGATION_START_CHANGED_REPLAN')
            finally:self.close(runtime)

    def test_headless_window_show_never_spawns_gui(self):
        with TemporaryDirectory() as directory:
            runtime,state=self.setup_runtime(directory)
            try:
                with patch('feedback_agent.demo.runtime.subprocess.run') as command:
                    with self.assertRaisesRegex(ValueError,'GUI_DISABLED_HEADLESS'):runtime.show_viewers()
                    command.assert_not_called()
            finally:self.close(runtime)
