"""Sequential reproducible controller comparison on the development plant, not Gazebo physics."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
import numpy as np
from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.control.trajectory import PathReference
from vehicle_execution.control.metrics import tracking_error, METRIC_VERSION
from vehicle_execution.execution import Execution
from vehicle_execution.observability.recording import Recorder
from generate_test_routes import make_routes


def cases():
    routes = make_routes()
    x = np.linspace(0, 8, 161)
    sine = [[float(v), float(0.4 * math.sin(2 * math.pi * v / 8))] for v in x]
    indices = sorted({0, 1, 2, 5, 9, 14, 20, 27, 35, 44, len(routes['C'])-1})
    return [('straight', routes['A'], State(), False),
            ('arc', routes['C'], State(), False),
            ('variable_curvature', sine, State(), False),
            ('nonuniform_arc', [routes['C'][i] for i in indices], State(), False),
            ('initial_offset', routes['A'], State(y_m=0.25, yaw_rad=0.08), False),
            ('state_disturbance', routes['B'], State(), True)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    parser.add_argument('--max-speed', type=float, default=1.0)
    args = parser.parse_args()
    destination = root / 'reports' / args.label
    destination.mkdir(parents=True, exist_ok=False)
    results = []
    for name, path, initial, disturbance in cases():
        reference = PathReference(path)
        for backend in ('baseline', 'qp'):
            engine = Execution(targets={'test': path[-1]}, config=Config(max_speed=args.max_speed))
            engine.state = State(**asdict(initial))
            engine.initial_state = asdict(initial)
            engine.controller_name = backend
            engine.controller = create_controller(backend)
            if hasattr(engine.controller, 'settings'):
                engine.controller_settings = asdict(engine.controller.settings)
            action = engine.follow_path('benchmark', engine.episode_id, 'test', path)
            recorder = Recorder(engine, root / 'runs/controller-benchmark')
            errors, headings, durations, speeds, steering_rates, controls = [], [], [], [], [], []
            previous = engine.steer
            wall_started = time.perf_counter()
            for step in range(1000):
                if disturbance and step == 20:
                    engine.state.y_m += 0.2
                    engine.state.yaw_rad += 0.1
                row = engine.step()
                recorder.append(row)
                metric = tracking_error(engine.state, path)
                errors.append(metric['cross_track_error_m'])
                headings.append(abs(metric['heading_error_rad']))
                if 'solve_duration_s' in row['diagnostic']:
                    durations.append(row['diagnostic']['solve_duration_s'])
                speeds.append(engine.state.speed_mps)
                controls.append(row['control']['acceleration_mps2'])
                steering_rates.append(abs(engine.steer-previous)/engine.config.dt)
                previous = engine.steer
                if not engine.active:
                    break
            status = engine.get_action(engine.episode_id, action['action_id'])
            recorder.close('completed' if not engine.active else 'interrupted')
            result = dict(case=name, controller=backend, status=status, metric_version=METRIC_VERSION, run_dir=str(recorder.directory.relative_to(root)),
                          lateral_rms_m=float(np.sqrt(np.mean(np.square(errors)))),
                          lateral_max_m=max(errors), heading_max_rad=max(headings),
                          final_position_error_m=math.hypot(engine.state.x_m-path[-1][0], engine.state.y_m-path[-1][1]),
                          final_speed_mps=engine.state.speed_mps, max_speed_mps=max(speeds),
                          configured_speed_limit_mps=args.max_speed, mean_speed_mps=float(np.mean(speeds)),
                          max_acceleration_mps2=max(abs(v) for v in controls), max_steering_rate_radps=max(steering_rates),
                          solve_p95_s=float(np.percentile(durations, 95)) if durations else None,
                          solve_max_s=max(durations) if durations else None,
                          simulated_duration_s=engine.sim_time, wall_duration_s=time.perf_counter()-wall_started)
            results.append(result)
            (destination / 'comparison.json').write_text(json.dumps(results, indent=2)+'\n', encoding='utf-8')
            print(json.dumps(result), flush=True)
    # Failures and regressions remain in the report; do not select only favorable cases.
    raise SystemExit(1 if any(r['status']['state'] != 'succeeded' for r in results) else 0)


if __name__ == '__main__':
    main()
