"""Untuned mirrored/amplitude/speed cases, with old-QP and unchanged baseline controls."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
import numpy as np
from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control.qp_mpc import QpMpc, QpSettings
from vehicle_execution.control.metrics import tracking_error
from vehicle_execution.execution import Execution
from vehicle_execution.observability.recording import Recorder
from generate_test_routes import make_routes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    parser.add_argument('--controller-config')
    parser.add_argument('--extra', action='store_true', help='Additional confirmation cases not used in the initial ablation')
    args = parser.parse_args()
    destination = root/'reports'/args.label
    destination.mkdir(parents=True, exist_ok=False)
    profile = json.loads((root/'configs/quality-profile.json').read_text())
    settings = json.loads(Path(args.controller_config).read_text()) if args.controller_config else {}
    cases = [('offset_left_015', .3, State(y_m=.15, yaw_rad=.05), None),
             ('offset_right_035', .3, State(y_m=-.35, yaw_rad=-.12), None),
             ('offset_speed06', .6, State(y_m=.25, yaw_rad=.08), None),
             ('opposing_heading', .3, State(y_m=.25, yaw_rad=-.1), None),
             ('disturbance_right_late', .3, State(), (40, -.2, -.1)),
             ('disturbance_speed06', .6, State(), (25, .2, .1))]
    if args.extra:
        cases = [('confirmation_offset045', .45, State(y_m=-.2, yaw_rad=-.06), None),
                 ('confirmation_disturbance045', .45, State(), (35,-.15,-.08)),
                 ('confirmation_offset030', .3, State(y_m=.3, yaw_rad=.1), None)]
    results = []
    for name, speed, initial, disturbance in cases:
        path = make_routes()['B' if disturbance else 'A']
        for backend in ('baseline', 'old_qp', 'qp'):
            engine = Execution(config=Config(max_speed=speed))
            engine.state = State(**asdict(initial))
            engine.initial_state = asdict(initial)
            engine.controller = (create_controller('baseline') if backend=='baseline' else
                                 QpMpc(QpSettings(position_weight=4, heading_weight=3, speed_scheduling=0)) if backend=='old_qp' else create_controller('qp', settings))
            engine.controller_name = 'baseline' if backend=='baseline' else 'qp'
            engine.controller_settings = asdict(engine.controller.settings) if backend!='baseline' else {}
            action = engine.follow_path('holdout', engine.episode_id, 'test', path)
            recorder = Recorder(engine, root/'runs/quality-holdout')
            errors, speeds = [], []
            bounded = True
            previous = 0
            for step in range(1000):
                if disturbance and step == disturbance[0]:
                    engine.state.y_m += disturbance[1]
                    engine.state.yaw_rad += disturbance[2]
                row = engine.step()
                recorder.append(row)
                errors.append(tracking_error(engine.state, path)['cross_track_error_m'])
                speeds.append(engine.state.speed_mps)
                bounded &= (abs(row['control']['acceleration_mps2'])<=engine.config.max_accel+1e-8 and
                            abs(engine.steer-previous)<=engine.config.steer_rate*engine.config.dt+1e-8 and
                            abs(engine.steer)<=engine.config.max_steer+1e-8)
                previous = engine.steer
                if not engine.active:
                    break
            recorder.close('completed' if not engine.active else 'interrupted')
            result = dict(case=name, backend=backend, max_speed=speed, initial_state=asdict(initial),
                          disturbance=disturbance, status=engine.get_action(engine.episode_id, action['action_id']),
                          rms_m=float(np.sqrt(np.mean(np.square(errors)))), max_error_m=max(errors),
                          mean_speed_mps=float(np.mean(speeds)), bounded=bounded,
                          duration_s=engine.sim_time, run_dir=str(recorder.directory.relative_to(root)))
            results.append(result)
            (destination/'results.json').write_text(json.dumps(results, indent=2))
            print(json.dumps(result), flush=True)
    checks = []
    for name, *_ in cases:
        group = {r['backend']:r for r in results if r['case']==name}
        checks.append(dict(case=name, passed=(group['qp']['rms_m']<=profile['recovery']['old_qp_rms_ratio']*group['old_qp']['rms_m']
                            and group['qp']['max_error_m']<=profile['recovery']['lateral_max_m']
                            and all(r['bounded'] and r['status']['state']=='succeeded' for r in group.values())),
                           qp_to_old_rms_ratio=group['qp']['rms_m']/group['old_qp']['rms_m']))
    (destination/'checks.json').write_text(json.dumps(checks, indent=2))
    raise SystemExit(0 if all(c['passed'] for c in checks) else 1)


if __name__ == '__main__':
    main()
