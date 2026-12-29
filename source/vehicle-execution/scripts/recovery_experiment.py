"""Fixed-input ablation on the mathematical plant; never a Gazebo acceptance substitute."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
import numpy as np
from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control.qp_mpc import QpMpc, QpSettings
from vehicle_execution.control.trajectory import PathReference
from vehicle_execution.execution import Execution
from compare_controllers import cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    args = parser.parse_args()
    destination = root/'reports'/args.label
    destination.mkdir(parents=True, exist_ok=False)
    profiles = [('baseline', {}, 15), ('qp_default', {}, 15),
                ('position20', {'position_weight': 20}, 15),
                ('heading1', {'heading_weight': 1}, 15),
                ('steering_cost_low', {'steering_weight': .02, 'steering_change_weight': .1}, 15),
                ('horizon30', {}, 30),
                ('horizon45', {}, 45),
                ('position20_heading1', {'position_weight': 20, 'heading_weight': 1}, 15)]
    results = []
    for name, overrides, horizon in profiles:
        for case, path, initial, disturbance in cases():
            if case not in ('initial_offset', 'state_disturbance', 'variable_curvature'):
                continue
            cfg = Config(max_speed=.3, horizon=horizon)
            engine = Execution(config=cfg)
            engine.state = State(**asdict(initial))
            fixed = dict(position_weight=4, heading_weight=3, speed_scheduling=0)
            fixed.update(overrides)
            engine.controller = create_controller('baseline') if name == 'baseline' else QpMpc(QpSettings(**fixed))
            action = engine.follow_path('experiment', engine.episode_id, 'test', path)
            ref = PathReference(path)
            rows, errors, speeds = [], [], []
            started = time.monotonic()
            for step in range(1000):
                if disturbance and step == 20:
                    engine.state.y_m += .2
                    engine.state.yaw_rad += .1
                row = engine.step()
                errors.append(ref.project(engine.state.x_m, engine.state.y_m)[1])
                speeds.append(engine.state.speed_mps)
                rows.append(row)
                if not engine.active:
                    break
            result = dict(profile=name, case=case, settings=asdict(engine.controller.settings) if name!='baseline' else {},
                          config=asdict(cfg), lateral_rms_m=float(np.sqrt(np.mean(np.square(errors)))),
                          lateral_max_m=max(errors), mean_speed_mps=float(np.mean(speeds)),
                          status=engine.get_action(engine.episode_id, action['action_id']),
                          wall_s=time.monotonic()-started)
            (destination/(name+'-'+case+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
            results.append(result)
            (destination/'results.json').write_text(json.dumps(results, indent=2))
            print(json.dumps({k:result[k] for k in ('profile','case','lateral_rms_m','status')}), flush=True)


if __name__ == '__main__':
    main()
