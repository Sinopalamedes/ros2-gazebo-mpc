from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest

from feedback_agent.demo.trajectory_view import navigation_plot,project,restore_plot
from feedback_agent.demo.result_store import ResultStore
from feedback_agent.demo.runtime import Runtime
from feedback_agent.state import ObservationMonitor

IDENTITY=dict(run_id='run',episode_id='episode')


def observation(index=1):
    return dict(contract_version='0.1',run_id='run',episode_id='episode',frame_id='world',validity='valid',
        observation_id=str(index),sim_time_s=float(index),vehicle_state=dict(x_m=float(index),y_m=0.,yaw_rad=.3,speed_mps=.2))


def navigation(identifier='plan'):
    return dict(plan_id=identifier,scope='runtime',identity=IDENTITY,start_pose=[0,0,0],goal_xy_m=[20,0],
        global_plan=dict(poses=[[0,0],[20,0]]),local_plan=dict(poses=[[0,0],[10,0]]))


def task():
    return dict(task_id='task',identity=IDENTITY,navigation_plot=navigation_plot(navigation()),
        reference=[[0,0],[10,0]],trajectory=[[0,0],[1,0]],final_observation=observation(2),
        active_segment=dict(index=2,count=2,status='executing',reference=[[10,0],[20,0]],revision='second',action_id='new-action'))


class TrajectoryViewTests(unittest.TestCase):
    def test_executable_preview_is_distinct_from_coarse_route(self):
        value=navigation_plot(navigation())
        self.assertEqual(value['planned_path'],[[0,0],[10,0]])
        self.assertEqual(value['guide_path'],[[0,0],[20,0]])

    def test_execution_projection_uses_current_prepared_plan(self):
        t=task();t['active_segment']['planned_path']=[[10,0],[20,0]]
        view=project(t,navigation(),observation(),True,IDENTITY,running=True)
        self.assertEqual(view['planned_path'],[[10,0],[20,0]])
    def test_current_local_is_bound_segment_not_preview_candidate(self):
        view=project(task(),navigation(),observation(),True,IDENTITY,running=True)
        self.assertEqual(view['mode'],'execution');self.assertEqual(view['local_path'],[[10,0],[20,0]])
        self.assertEqual(view['active_segment']['action_id'],'new-action');self.assertTrue(view['vehicle_live'])

    def test_unsubmitted_new_plan_does_not_mix_old_task_trajectory(self):
        view=project(task(),navigation('different'),observation(),True,IDENTITY)
        self.assertEqual(view['mode'],'preview');self.assertEqual(view['actual_path'],[])
        self.assertIsNone(view['task_id']);self.assertIsNone(view['active_segment'])

    def test_offline_map_local_preview_never_draws_world_vehicle(self):
        city=navigation('city');city['scope']='karlsruhe';city.pop('identity')
        view=project(task(),city,observation(),True,IDENTITY)
        self.assertEqual(view['frame_id'],'map_local');self.assertFalse(view['vehicle_live'])
        self.assertIsNone(view['vehicle']);self.assertEqual(view['actual_path'],[])

    def test_prepared_segment_not_claimed_as_accepted(self):
        t=task();t['active_segment']['status']='prepared'
        self.assertEqual(project(t,navigation(),observation(),True,IDENTITY,running=True)['local_path'],[])

    def test_stale_and_history_never_mark_vehicle_live(self):
        stale=project(task(),navigation(),observation(),False,IDENTITY,running=True)
        self.assertEqual(stale['vehicle_kind'],'stale');self.assertEqual(len(stale['actual_path']),2)
        history=project(task(),None,observation(99),True,IDENTITY,history=True)
        self.assertEqual(history['vehicle_kind'],'historical');self.assertEqual(history['vehicle']['x_m'],2.)

    def test_other_episode_observation_not_used_as_current_vehicle(self):
        other=observation();other['episode_id']='wrong'
        view=project(task(),navigation(),other,True,IDENTITY,running=True)
        self.assertFalse(view['vehicle_live']);self.assertIsNone(view['vehicle'])

    def test_legacy_history_restored_without_restoring_navigation_authority(self):
        with TemporaryDirectory() as root:
            store=ResultStore(root);identifier='a'*32;directory=store.directory(identifier);directory.mkdir()
            (directory/'context.json').write_text(json.dumps(dict(navigation=navigation())),encoding='utf-8')
            (directory/'segment-plans.jsonl').write_text(json.dumps(dict(point_id='end',poses=[[10,0],[20,0]])),encoding='utf-8')
            view=restore_plot(store,dict(task_id=identifier,points=['first','end'],trajectory=[[1,0]],action_id='last'))
            self.assertEqual(view['navigation_plot']['plan_id'],'plan')
            self.assertEqual(view['active_segment']['reference'],[[10,0],[20,0]])
            self.assertEqual(view['active_segment']['status'],'historical_unverified')
            self.assertEqual(project(view,None,None,False,None,history=True)['local_path'],[])
            runtime=Runtime(root,headless=True)
            try:self.assertIsNone(runtime.navigation);self.assertFalse(runtime.navigation_readiness()['ready'])
            finally:runtime.close()

    def test_legacy_bound_reference_requires_matching_trace_point(self):
        with TemporaryDirectory() as root:
            store=ResultStore(root);identifier='b'*32;directory=store.directory(identifier);directory.mkdir()
            (directory/'context.json').write_text(json.dumps(dict(navigation=navigation())),encoding='utf-8')
            (directory/'segment-plans.jsonl').write_text(json.dumps(dict(point_id='end',poses=[[10,0],[20,0]])),encoding='utf-8')
            (directory/'trace.jsonl').write_text(json.dumps(dict(event='action_bound',point_id='end',action_id='accepted')),encoding='utf-8')
            view=restore_plot(store,dict(task_id=identifier,points=['first','end'],action_id='accepted'))
            self.assertEqual(view['active_segment']['status'],'historical_reference')
            self.assertEqual(project(view,None,None,False,None,history=True)['local_path'],[[10,0],[20,0]])

    def test_independent_observations_deduplicate_and_bind_current_task(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                runtime.current_id='task';runtime.task_running=True;runtime.running_view=task()
                runtime.capture_plot_observation(observation(3));runtime.capture_plot_observation(observation(3))
                self.assertEqual(len(runtime.running_view['trajectory']),3)
                wrong=observation(4);wrong['episode_id']='wrong';runtime.capture_plot_observation(wrong)
                self.assertEqual(len(runtime.running_view['trajectory']),3)
            finally:runtime.task_running=False;runtime.close()

    def test_action_binding_updates_only_current_segment(self):
        with TemporaryDirectory() as root:
            runtime=Runtime(root,headless=True)
            try:
                runtime.current_id='task';runtime.running_view=task();runtime.running_view.update(events=[],decisions=[])
                runtime.publish(dict(event='intent',tool='navigate_to',request_id='request'))
                runtime.publish(dict(event='action_bound',action_id='accepted'))
                segment=runtime.running_view['active_segment']
                self.assertEqual((segment['action_id'],segment['request_id']),('accepted','request'))
            finally:runtime.close()

    def test_presentation_callback_failure_does_not_invalidate_monitor(self):
        calls=[]
        def callback(value):calls.append(value['observation_id']);raise RuntimeError('display only')
        monitor=ObservationMonitor(lambda:observation(), 'run','episode',interval_s=.01,on_sample=callback)
        try:
            monitor.start();monitor.wait_initial();time.sleep(.04)
            self.assertEqual(calls,['1']);self.assertTrue(monitor.snapshot()['usable'])
        finally:monitor.close()


if __name__=='__main__':unittest.main()
