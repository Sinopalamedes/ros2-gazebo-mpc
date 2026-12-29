"""Offline independent metric/timing/response audit; never rewrites original runs."""
import argparse
import bisect
import json
import math
from pathlib import Path
import statistics
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from vehicle_execution.control import State
from vehicle_execution.control.metrics import tracking_error


def distribution(values):
    if not values:
        return dict(samples=0, median_s=None, p95_s=None, p99_s=None, max_s=None)
    values = sorted(values)
    def percentile(fraction):
        index = (len(values)-1)*fraction
        lower, upper = math.floor(index), math.ceil(index)
        return values[lower]+(index-lower)*(values[upper]-values[lower])
    return dict(samples=len(values), median_s=statistics.median(values), p95_s=percentile(.95),
                p99_s=percentile(.99), max_s=max(values))


def analyze(directory):
    directory = directory.resolve()
    manifest = json.loads((directory/'manifest.json').read_text())
    report = json.loads((directory/'report.json').read_text())
    rows = [json.loads(s) for s in (directory/'trajectory.jsonl').read_text().splitlines()]
    paths = manifest['reference_paths']
    if len(paths)!=1:
        raise ValueError('Audit requires exactly one reference; multi-action paths must be correlated first')
    path = paths[0]
    errors = [tracking_error(State(**r['observation']['vehicle_state']), path)['cross_track_error_m'] for r in rows]
    metric_deltas = [abs(error-r['diagnostic']['cross_track_error_m']) for r,error in zip(rows,errors)
                     if 'cross_track_error_m' in r['diagnostic']]
    fields = ['control_round_trip_s','solve_duration_s','qp_solve_time_s','qp_build_time_s','qp_update_time_s',
              'server_elapsed_s','server_queue_and_tf_wait_s','server_tf_lookup_s','server_reference_transform_s',
              'server_controller_s','client_publish_s','client_receive_to_return_s','transport_and_client_s']
    times = [r['observation']['sim_time_s'] for r in rows]
    dt = manifest['config']['dt']
    aligned = []
    skipped_override, skipped_alignment = 0, 0
    for r in rows:
        diagnostic = r['diagnostic']
        prediction = diagnostic.get('predicted_states')
        controls = diagnostic.get('control_sequence')
        if diagnostic.get('solver_status') not in ('solved', 'finite_candidates_optimal'):
            continue
        if controls and abs(controls[0][0]-r['control']['acceleration_mps2'])>1e-3:
            skipped_override += 1
            continue
        t = r['observation']['sim_time_s']
        index = bisect.bisect_left(times, t+dt)
        candidates = [i for i in (index-1,index) if 0<=i<len(rows) and times[i]>t]
        if not candidates:
            skipped_alignment += 1
            continue
        best = min(candidates, key=lambda i:abs(times[i]-t-dt))
        if abs(times[best]-t-dt)>.02:
            skipped_alignment += 1
            continue
        v = r['observation']['vehicle_state']['speed_mps']
        next_v = rows[best]['observation']['vehicle_state']['speed_mps']
        predicted_speed = (prediction[1][3] if prediction else
                           max(0.0, min(manifest['config']['max_speed'], v+r['control']['acceleration_mps2']*dt)))
        aligned.append(dict(time_s=t, target_time_s=t+dt, aligned_time_s=times[best],
                            speed_mps=v, predicted_speed_mps=predicted_speed, measured_speed_mps=next_v,
                            prediction_source='qp_sequence' if prediction else 'kinematic_speed_integrator',
                            residual_mps=next_v-predicted_speed, acceleration_mps2=r['control']['acceleration_mps2'],
                            measured_acceleration_mps2=(next_v-v)/(times[best]-t)))
    braking = [r for r in aligned if r['acceleration_mps2']<-.5 and r['speed_mps']>.1]
    return dict(run_dir=str(directory.relative_to(root)), source_sha256=manifest['source_sha256'],
                controller=manifest['controller_backend'], config=manifest['config'],
                status=report['status'], stop_verified=report['stop_verified'], samples=len(rows),
                lateral_rms_m=math.sqrt(statistics.mean(e*e for e in errors)) if errors else None,
                lateral_max_m=max(errors) if errors else None,
                online_offline_max_delta_m=max(metric_deltas) if metric_deltas else None,
                actual_max_speed_mps=max(r['observation']['vehicle_state']['speed_mps'] for r in rows),
                control_errors=[r['diagnostic']['controller_error'] for r in rows if 'controller_error' in r['diagnostic']],
                timing={field:distribution([r['diagnostic'][field] for r in rows if field in r['diagnostic']]) for field in fields},
                response=dict(aligned_samples=len(aligned), skipped_override=skipped_override,
                              skipped_alignment=skipped_alignment, braking_samples=len(braking),
                              braking_mean_residual_mps=statistics.mean(r['residual_mps'] for r in braking) if braking else None,
                              braking_measured_acceleration_mps2=statistics.mean(r['measured_acceleration_mps2'] for r in braking) if braking else None,
                              interpretation='Aligned observation, not identified actuator dynamics'),
                aligned_predictions=aligned)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = root/args.output
    if output.exists():
        raise SystemExit('Refusing to overwrite audit')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(analyze(root/args.run_dir), indent=2))
    print(output)
