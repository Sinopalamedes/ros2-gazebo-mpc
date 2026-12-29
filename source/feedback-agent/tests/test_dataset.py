"""Offline data quality/causal projection. No transport, P1 import or motion."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.observability.dataset import audit


def obs(stamp=0.,sample='o0',**state):
    values=dict(x_m=0.,y_m=0.,yaw_rad=0.,speed_mps=0.);values.update(state)
    return dict(run_id='run',episode_id='episode',observation_id=sample,sim_time_s=stamp,
                frame_id='world',contract_version='0.1',validity='valid',vehicle_state=values)


def transition(request='r0',tool='get_action'):
    return dict(schema_version='p2-transition-0.1',run_id='run',episode_id='episode',
                request_id=request,task_id='task',step_id='step',action_id='action',point_id='A',tool=tool,
                observation_before=obs(),observation_after=obs(.1,'o1',x_m=.01),duration_sim_s=.1,
                result_status='observed',result=dict(state='running',goal_verified=False),error_code=None)


class DatasetTests(unittest.TestCase):
    def setUp(self):
        self.directory=TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        self.root=Path(self.directory.name)

    def source(self,name,records,*,tail=b'',final='completed'):
        path=self.root/name;path.mkdir()
        (path/'profile.json').write_text(json.dumps(dict(run_id='run',episode_id='episode',backend='p1-mathematical')),encoding='utf-8')
        payload=b''.join((json.dumps(dict(event='transition',transition=t))+'\n').encode() for t in records)
        (path/'trace.jsonl').write_bytes(payload+tail)
        if final is not None:(path/'result.json').write_text(json.dumps(dict(state=final)),encoding='utf-8')
        return path

    def test_future_truth_ids_and_unlisted_fields_never_enter_features(self):
        t=transition();t['fault_truth']='hidden-answer';t['observation_before']['secret']='not-a-feature'
        t['result']['secret']='not-an-outcome';t['observation_after']['vehicle_state']['x_m']=999.
        rows,m=audit([self.source('one',[t])])
        self.assertEqual(set(rows[0]['model_input']),{'x_m','y_m','yaw_sin','yaw_cos','speed_mps'})
        self.assertEqual(rows[0]['model_input']['x_m'],0.)
        self.assertEqual(rows[0]['outcome']['after_features']['x_m'],999.)
        self.assertNotIn('hidden-answer',json.dumps(rows));self.assertNotIn('secret',json.dumps(rows))
        self.assertEqual(rows[0]['metadata']['action_id'],'action')
        self.assertFalse(m['training_ready'])

    def test_missing_outcome_is_unknown_not_zero_or_failure(self):
        t=transition();t.update(result=None,result_status='unknown',observation_after=None,error_code='COMMAND_UNCERTAIN')
        rows,m=audit([self.source('unknown',[t],final='command_uncertain')])
        self.assertEqual(rows[0]['outcome']['status'],'unknown')
        self.assertIsNone(rows[0]['outcome']['after_features'])
        self.assertIsNone(rows[0]['outcome']['duration_sim_s'])
        self.assertIsNone(rows[0]['outcome']['goal_verified'])
        self.assertFalse(rows[0]['eligibility']['observation_pair'])
        self.assertEqual(m['sources'][0]['episode_result'],'command_uncertain')

    def test_polling_and_zero_time_are_not_recovery_or_dynamics(self):
        t=transition();t['observation_after']=deepcopy(t['observation_before']);t['duration_sim_s']=0.
        rows,m=audit([self.source('poll',[t])])
        self.assertEqual(m['roles'],{'supervision-poll':1})
        self.assertEqual(m['counts']['repeated_observation_pair'],1)
        self.assertFalse(rows[0]['eligibility']['observation_pair'])
        self.assertIn('INSUFFICIENT_RECOVERY_ACTION_ALTERNATIVES',m['blockers'])

    def test_conflicting_observation_excludes_entire_episode(self):
        first=transition('a');second=transition('b')
        second['observation_before']=obs(.1,'o1',x_m=5.)
        second['observation_after']=obs(.2,'o2',x_m=6.)
        rows,m=audit([self.source('conflict',[first,second])])
        self.assertEqual(rows,[])
        self.assertGreater(m['counts']['conflicting_observation'],0)

    def test_identity_mismatch_is_rejected(self):
        t=transition();t['observation_after']['episode_id']='other'
        rows,m=audit([self.source('identity',[t])])
        self.assertEqual(rows,[])
        self.assertEqual(m['counts']['rejected_OBSERVATION_IDENTITY_MISMATCH'],1)

    def test_duplicates_deduplicate_and_stay_in_one_episode_split(self):
        t=transition();one=self.source('one',[t]);two=self.source('two',[t])
        rows,m=audit([one,two])
        self.assertEqual(len(rows),1);self.assertEqual(m['episodes'],1)
        self.assertEqual(m['counts']['duplicate_transition'],1)
        self.assertEqual(sum(len(v) for v in m['split_groups'].values()),1)

    def test_conflicting_request_id_cannot_create_another_sample(self):
        a=transition();b=transition(tool='navigate_to')
        rows,m=audit([self.source('request',[a,b])])
        self.assertEqual(rows,[]);self.assertEqual(m['counts']['conflicting_transition'],1)

    def test_contradictory_episode_results_do_not_create_mixed_labels(self):
        one=self.source('success',[transition()],final='completed')
        two=self.source('failure',[transition()],final='failed')
        rows,m=audit([one,two])
        self.assertEqual(rows,[])
        self.assertEqual(m['counts']['conflicting_episode_result'],1)

    def test_time_rollback_and_duration_mismatch_are_not_training_pairs(self):
        t=transition();t['duration_sim_s']=4.
        rows,m=audit([self.source('duration',[t])])
        self.assertEqual(m['counts']['duration_mismatch'],1)
        self.assertFalse(rows[0]['eligibility']['observation_pair'])
        t=transition();t['observation_before']=obs(1.,'later')
        rows,m=audit([self.source('rollback',[t])])
        self.assertEqual(rows,[]);self.assertEqual(m['counts']['rejected_TIME_ROLLBACK'],1)

    def test_truncated_tail_is_reported_without_fabricating_an_outcome(self):
        path=self.source('truncated',[transition()],tail=b'{"event":',final=None)
        rows,m=audit([path]);self.assertEqual(len(rows),1)
        self.assertEqual(m['counts']['truncated_tail'],1)
        self.assertIsNone(m['sources'][0]['episode_result'])

    def test_nonfinite_json_and_invalid_source_count_are_rejected(self):
        with self.assertRaises(ValueError):audit([])
        path=self.source('nan',[transition()]);(path/'profile.json').write_text('{"run_id":NaN}',encoding='utf-8')
        with self.assertRaises(ValueError):audit([path])

    def test_input_limits_are_checked_before_loading_or_export(self):
        path=self.source('limits',[transition()])
        with self.assertRaisesRegex(ValueError,'INVALID_SOURCE_COUNT'):audit([path]*9)
        (path/'trace.jsonl').write_bytes(b' '*(8388608+1))
        with self.assertRaisesRegex(ValueError,'INPUT_TOO_LARGE'):audit([path])

    def test_cli_does_not_overwrite_output_and_exports_only_projected_rows(self):
        source=self.source('cli',[transition()]);output=self.root/'export'
        args=[sys.executable,'-m','feedback_agent.observability.dataset','--run-dir',str(source),'--output',str(output)]
        first=subprocess.run(args,capture_output=True,text=True,timeout=5)
        self.assertEqual(first.returncode,0,first.stderr)
        self.assertTrue((output/'audit.json').exists())
        second=subprocess.run(args,capture_output=True,text=True,timeout=5)
        self.assertEqual(second.returncode,2)
        self.assertIn('OUTPUT_EXISTS',second.stderr)


if __name__=='__main__':unittest.main()
