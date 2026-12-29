"""CLI settings must survive task argument expansion; no simulator required."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import accept_speed_tracking as runner


class SpeedRunnerTests(unittest.TestCase):
    def test_failed_control_without_target_is_not_a_zero_speed_error(self):
        with tempfile.TemporaryDirectory() as temporary:
            run=Path(temporary)
            implementation=dict(backend='python')
            manifest=dict(reference_paths=[[[0,0],[12,0]]],config={},controller_settings={},source_sha256='source',
                runtime_dir=str(run),actuator_implementation=implementation,mpc_core_implementation=implementation,
                mpc_node_implementation=implementation)
            (run/'manifest.json').write_text(json.dumps(manifest))
            (run/'cleanup.json').write_text(json.dumps(dict(remaining_pids=[])))
            rows=[dict(observation=dict(vehicle_state=dict(x_m=3,y_m=0,speed_mps=.5)),diagnostic=dict(target_speed_mps=.5)),
                  dict(observation=dict(vehicle_state=dict(x_m=3.1,y_m=0,speed_mps=.5)),diagnostic=dict(controller_error='MPC_TIMEOUT'))]
            (run/'trajectory.jsonl').write_text('\n'.join(json.dumps(r) for r in rows))
            plan=dict(source_sha256='source',controller_settings={},speed_window_station_m=[2,8],gates=dict(
                terminal_abs_error_m=.2,max_overshoot_m=.1,final_speed_mps=.05,nominal_lateral_rms_m=.06,
                nominal_lateral_max_m=.15,round_trip_s=.08,window_min_samples=1,window_rms_mps=.15,window_max_abs_mps=.2))
            metrics=dict(terminal_abs_error_m=.1,max_overshoot_m=0,final_speed_mps=0)
            old=dict(stop_verified=True,status=dict(state='failed'),lateral_rms_m=0,lateral_max_m=0,
                timing=dict(control_round_trip_s=dict(max_s=.081)))
            with patch.object(runner,'summarize',return_value=metrics),patch.object(runner,'analyze',return_value=old):
                result=runner.audit(run,plan,straight=True)
            self.assertEqual(result['window']['samples'],1)
            self.assertFalse(result['passed']);self.assertFalse(result['checks']['succeeded'])
            self.assertFalse(result['checks']['timing'])

    def test_case_arguments_do_not_replace_cli_settings(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            (root/'reports').mkdir()
            plan=dict(targets=['A'],repetitions=1,straight_spacings_m=[],fault_cases=[])
            (root/'plan.json').write_text(json.dumps(plan))
            (root/'settings.json').write_text(json.dumps({'reference_mode':'arc_length'}))
            fake=SimpleNamespace(returncode=0,communicate=lambda **kwargs:('RUN_DIR=runs/test\n',''))
            with patch.object(runner,'root',root),patch.object(sys,'argv',['accept','--plan','plan.json','--settings','settings.json','--label','test','--domain','82']),\
                 patch.object(runner.subprocess,'Popen',return_value=fake) as launch,patch.object(runner,'audit',return_value={'passed':True}):
                self.assertEqual(runner.main(),0)
                command=launch.call_args.args[0]
                self.assertEqual(command[command.index('--controller-config')+1],'settings.json')
                self.assertEqual(command[-2:],['--target','A'])
                self.assertEqual(launch.call_args.kwargs['env']['ROS_DOMAIN_ID'],'82')
