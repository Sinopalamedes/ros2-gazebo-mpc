from copy import deepcopy
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from feedback_agent.demo.tracking_quality import bind,sample,verify,finish
from feedback_agent.demo.trajectory_view import project
from feedback_agent.demo.runtime import Runtime
from feedback_agent.planning.lab import make_case


def view():
    return dict(task_id='task',state='completed',identity=dict(run_id='run',episode_id='episode'),
                active_segment=dict(reference=[[0,0],[2,0]],revision='first',action_id='action',status='executing'))


def obs(index,x=0.,y=0.):
    return dict(run_id='run',episode_id='episode',frame_id='world',validity='valid',
                observation_id=str(index),sim_time_s=index*.1,vehicle_state=dict(x_m=x,y_m=y,yaw_rad=0.,speed_mps=.5))


class TrackingQualityTests(unittest.TestCase):
    def test_arrival_and_bad_sampled_tracking_remain_separate(self):
        v=view();bind(v)
        for i in range(1,4):sample(v,obs(i,x=i*.1,y=.2))
        verify(v);finish(v,'completed',True)
        self.assertEqual(v['state'],'completed')
        self.assertEqual(v['tracking_quality']['status'],'failed')
        self.assertAlmostEqual(v['tracking_quality']['rms_m'],.2)
        self.assertFalse(v['tracking_quality']['control_report_equivalent'])

    def test_wrong_identity_invalid_and_duplicate_samples_do_not_count(self):
        v=view();bind(v);sample(v,obs(1));sample(v,obs(1))
        wrong=obs(2);wrong['episode_id']='old';sample(v,wrong)
        bad=obs(3);bad['validity']='invalid';sample(v,bad)
        self.assertEqual(v['tracking_quality']['samples'],1)

    def test_each_action_uses_its_own_reference(self):
        v=view();bind(v)
        for i in range(1,4):sample(v,obs(i,x=i*.1))
        verify(v)
        v['active_segment']=dict(reference=[[10,10],[12,10]],revision='second',action_id='new',status='executing')
        bind(v)
        for i in range(4,7):sample(v,obs(i,x=10.+i*.1,y=10.))
        verify(v);finish(v,'completed',True)
        self.assertEqual(v['tracking_quality']['status'],'passed')
        self.assertEqual(v['tracking_quality']['segments'],2)
        self.assertAlmostEqual(v['tracking_quality']['max_m'],0.)

    def test_gaps_and_incomplete_task_cannot_pass_quality(self):
        v=view();bind(v)
        for i in (1,2,20):sample(v,obs(i,x=.1))
        verify(v);finish(v,'completed',True)
        self.assertEqual(v['tracking_quality']['status'],'insufficient')
        finish(v,'failed',True)
        self.assertEqual(v['tracking_quality']['status'],'incomplete')

    def test_missing_start_and_missing_identity_cannot_pass(self):
        v=view();v['active_segment']['start_sim_time_s']=0.;bind(v)
        for i in (10,11,12):sample(v,obs(i,x=.1))
        verify(v);finish(v,'completed',True)
        self.assertEqual(v['tracking_quality']['status'],'insufficient')
        v=view();v['identity']={};self.assertFalse(bind(v));finish(v,'completed',True)
        self.assertEqual(v['tracking_quality']['status'],'unavailable')

    def test_duplicate_binding_does_not_reset_counts_and_final_metrics_are_frozen(self):
        v=view();bind(v);sample(v,obs(1));bind(v)
        self.assertEqual(v['tracking_quality']['samples'],1)
        verify(v);finish(v,'failed',True);before=deepcopy(v['tracking_quality'])
        self.assertFalse(sample(v,obs(2)))
        self.assertEqual(v['tracking_quality'],before)

    def test_preview_does_not_show_previous_quality(self):
        v=view();bind(v);sample(v,obs(1))
        v['navigation_plot']=dict(plan_id='old',identity=v['identity'],frame_id='world')
        p=dict(plan_id='new',scope='runtime',identity=v['identity'],global_plan={},local_plan={})
        self.assertIsNone(project(v,p,obs(2),True,v['identity'])['tracking_quality'])

    def test_navigation_algorithms_share_verified_low_speed_scope(self):
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True)
            try:
                case=make_case('open',11);r.connected=True;r.info=dict(identity=dict(run_id='run',episode_id='episode'))
                r.config=dict(max_speed=1.,stop_speed=.05);r.inputs=dict(map=case['map'],vehicle=case['vehicle'])
                observation=obs(1);observation['vehicle_state']['speed_mps']=0.
                r.monitor=SimpleNamespace(snapshot=lambda:dict(usable=True,observation=observation))
                args=dict(scope='runtime',start=[0.,0.,0.],goal=[8.,3.],selection=dict(local_planner='curvature_hybrid_astar'))
                r.plan_navigation(args);self.assertEqual(r.navigation['desired_speed_mps'],.5)
                args['selection']={};r.plan_navigation(args);self.assertEqual(r.navigation['desired_speed_mps'],.5)
            finally:r.monitor=None;r.connected=False;r.close()

    def test_runtime_polling_reuses_metrics_instead_of_recomputing_trajectory(self):
        import feedback_agent.demo.tracking_quality as quality
        with TemporaryDirectory() as root:
            r=Runtime(root,headless=True)
            try:
                r.current_id='task';r.task_running=True;r.running_view=view()
                r.running_view.update(events=[],decisions=[],trajectory=[],reference=[],points=['goal'])
                r.publish(dict(event='action_bound',action_id='action'))
                with patch.object(quality,'guide_distance',wraps=quality.guide_distance) as distance:
                    r.capture_plot_observation(obs(1,x=.1));r.capture_plot_observation(obs(1,x=.1))
                    self.assertEqual(distance.call_count,1)
                    for _ in range(3):r.snapshot()
                    self.assertEqual(distance.call_count,1)
                self.assertEqual(r.running_view['tracking_quality']['samples'],1)
            finally:r.task_running=False;r.close()


if __name__=='__main__':unittest.main()
