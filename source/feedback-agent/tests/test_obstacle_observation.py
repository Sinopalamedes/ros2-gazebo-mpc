import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from feedback_agent.demo.obstacle_observation import read_lidar,plan_after_obstacle
from unittest.mock import patch


class ObstacleObservationTests(unittest.TestCase):
    def test_sensor_failure_and_stop_policy_do_not_plan_or_authorize_motion(self):
        for scan,policy,reason in [
            (dict(status='unavailable'),'static_detour','OBSTACLE_SENSOR_UNAVAILABLE'),
            (dict(status='valid',obstacle_detected=False),'static_detour','OBSTACLE_NOT_CONFIRMED'),
            (dict(status='valid',obstacle_detected=True),'conservative_stop','OBSTACLE_POLICY_STOP')]:
            with self.subTest(reason=reason),patch('feedback_agent.planning.road_scene.plan_road') as planner:
                result=plan_after_obstacle({}, {},[0,0,0],[5,0],dict(decision=policy),scan)
                self.assertEqual(result['reason'],reason)
                self.assertEqual(result['status'],'not_found')
                planner.assert_not_called()

    def test_detour_decision_requires_validated_plan(self):
        scan=dict(status='valid',obstacle_detected=True)
        for status,selected in [('found','DETOUR_VALIDATED'),('not_found','STOP_NO_VALID_DETOUR')]:
            with self.subTest(status=status),patch('feedback_agent.planning.road_scene.plan_road',return_value=dict(status=status)):
                result=plan_after_obstacle({}, {},[0,0,0],[5,0],dict(decision='static_detour'),scan)
                self.assertEqual(result['obstacle_decision']['selected'],selected)

    def test_fresh_matching_scan_detects_obstacle_and_clear_scan_does_not(self):
        with TemporaryDirectory() as directory:
            value=dict(schema_version='vehicle-lidar-0.1',launch_id='ours',frame_id='limo_lidar',
                       beams=360,received_monotonic_s=10.,sim_time_s=5.,front_min_m=1.2)
            path=Path(directory)/'lidar-observation.json'
            path.write_text(json.dumps(value))
            self.assertTrue(read_lidar(directory,'ours',5.1,now=10.1)['obstacle_detected'])
            value['front_min_m']=None
            path.write_text(json.dumps(value))
            self.assertFalse(read_lidar(directory,'ours',5.1,now=10.1)['obstacle_detected'])

    def test_stale_wrong_identity_and_missing_scan_never_authorize_motion(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'lidar-observation.json'
            self.assertEqual(read_lidar(directory,'ours',5.,now=10.)['status'],'unavailable')
            for launch,stamp in [('other',10.),('ours',1.)]:
                value=dict(schema_version='vehicle-lidar-0.1',launch_id=launch,frame_id='limo_lidar',beams=360,
                           received_monotonic_s=stamp,sim_time_s=5.,front_min_m=1.)
                path.write_text(json.dumps(value))
                self.assertEqual(read_lidar(directory,'ours',5.,now=10.1)['status'],'unavailable')
