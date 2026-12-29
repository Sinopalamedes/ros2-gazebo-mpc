import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import unittest

from feedback_agent.demo.runtime import Runtime
from feedback_agent.demo.provider import TARGETS
from feedback_agent.demo.joint import geometry_from_urdf, scenario, P1_SOURCE
from feedback_agent.demo.gazebo_scenarios import world_map
from feedback_agent.planning.candidates import candidates
from feedback_agent.planning.search import search
from feedback_agent.planning.geometry import validate_candidate


class MissionExtensionTests(unittest.TestCase):
    def test_stale_connection_rebuilds_channels_without_launch(self):
        with TemporaryDirectory() as directory:
            runtime = Runtime(directory, headless=True)
            try:
                runtime.connected = True
                runtime.monitor = SimpleNamespace(snapshot=lambda: dict(usable=False))
                with patch.object(runtime, 'detach', side_effect=lambda: setattr(runtime, 'connected', False)) as detach:
                    with patch('feedback_agent.demo.runtime.subprocess.Popen') as spawn:
                        with self.assertRaisesRegex(ValueError, 'NO_EXISTING_P1'):
                            runtime.connect()
                        detach.assert_called_once()
                        spawn.assert_not_called()
            finally:
                runtime.monitor = None
                runtime.close()

    def test_stop_vehicle_and_pause_do_not_destroy_provider(self):
        with TemporaryDirectory() as directory:
            runtime=Runtime(directory,headless=True)
            try:
                info=dict(identity=dict(run_id='same'))
                runtime.info=info;runtime.connected=True
                runtime.last_environment=SimpleNamespace(run_id='same',episode_id='episode',
                    stop_vehicle=lambda *args:dict(stop_verified=True))
                runtime.stop_vehicle()
                self.assertIs(runtime.info,info);self.assertTrue(runtime.connected)
                runtime.task_running=runtime.busy=True;runtime.current_id='task'
                runtime.command('stop_p1',dict(task_id='task'))
                self.assertTrue(runtime.pause_requested);self.assertTrue(runtime.cancelled.is_set())
                self.assertTrue(runtime.jobs.empty());self.assertIs(runtime.info,info)
            finally:
                runtime.task_running=runtime.busy=False;runtime.close()

    def test_connect_without_existing_provider_never_launches(self):
        with TemporaryDirectory() as directory:
            runtime=Runtime(directory,headless=True)
            try:
                with patch('feedback_agent.demo.runtime.subprocess.Popen') as spawn:
                    with self.assertRaisesRegex(ValueError,'NO_EXISTING_P1'):runtime.connect()
                    spawn.assert_not_called()
            finally:runtime.close()

    def test_paused_task_cannot_resume_on_new_instance(self):
        with TemporaryDirectory() as directory:
            runtime=Runtime(directory,headless=True)
            try:
                runtime.connected=True;runtime.info=dict(identity=dict(run_id='new'))
                runtime.paused_ticket=dict(identity=dict(run_id='old'),remaining=['A'],task_id='old-task')
                with self.assertRaisesRegex(ValueError,'PAUSED_INSTANCE_CHANGED'):runtime.command('resume')
                self.assertTrue(runtime.jobs.empty())
            finally:runtime.close()

    def test_candidates_rank_only_valid_found_routes(self):
        vehicle=geometry_from_urdf(P1_SOURCE.parent/'description/vehicle.urdf',SimpleNamespace(wheelbase=1.,max_steer=.5))
        result=candidates(scenario('curve'),vehicle,[0.,0.,0.],TARGETS,['A','B'],relay=True)
        feasible=[row for row in result['candidates'] if row['feasible']]
        self.assertEqual(len(feasible),2)
        self.assertEqual(next(r for r in feasible if r['id']==result['recommended'])['length_m'],min(r['length_m'] for r in feasible))
        self.assertNotEqual(feasible[0]['poses'],feasible[1]['poses'])
        self.assertIn('not globally optimal',result['criterion'])

    def test_shared_static_obstacle_blocks_old_arc_and_allows_checked_alternatives(self):
        spec=importlib.util.spec_from_file_location('generator',P1_SOURCE.parent/'scripts/generate_world.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        vehicle=geometry_from_urdf(P1_SOURCE.parent/'description/vehicle.urdf',SimpleNamespace(wheelbase=1.,max_steer=.5))
        with TemporaryDirectory() as directory:
            p=Path(directory)/'world.sdf';p.write_text(module.build(route_obstacle=True))
            grid=world_map(p,dict(world='route-obstacle',step_size_s=.001))
            self.assertEqual(grid['cells'][28][32],1)
            old=search(scenario('curve'),vehicle,[0.,0.,0.],TARGETS['A'])
            checked=validate_candidate(dict(schema_version='p2-path-check-0.1',map=grid,vehicle=vehicle,
                start_pose=[0.,0.,0.],goal_xy_m=TARGETS['A'],poses=old['poses']))
            self.assertEqual(checked['status'],'rejected')
            result=candidates(grid,vehicle,[0.,0.,0.],TARGETS,['A','B'],relay=True)
            self.assertTrue(result['recommended'])
            self.assertTrue(all(row['feasible'] for row in result['candidates']))
