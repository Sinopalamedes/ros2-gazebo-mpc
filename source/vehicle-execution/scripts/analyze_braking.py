"""Align one-step speed predictions to measured simulation time for a reproducible braking review."""
import argparse
import bisect
import csv
import json
from pathlib import Path
import statistics

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--run-dir', required=True)
parser.add_argument('--output', required=True)
args = parser.parse_args()
directory = root / args.run_dir
destination = root / args.output
destination.mkdir(parents=True, exist_ok=False)
manifest = json.loads((directory/'manifest.json').read_text())
report = json.loads((directory/'report.json').read_text())
rows = [json.loads(line) for line in (directory/'trajectory.jsonl').read_text().splitlines()]
times = [row['observation']['sim_time_s'] for row in rows]
dt = manifest['config']['dt']
aligned = []
for row in rows:
    predicted = row['diagnostic'].get('predicted_states')
    if not predicted or len(predicted) < 2:
        continue
    observation = row['observation']
    t = observation['sim_time_s']
    target = t + dt
    index = bisect.bisect_left(times, target)
    candidates = [i for i in (index-1, index) if 0 <= i < len(rows) and times[i] > t]
    if not candidates:
        continue
    best = min(candidates, key=lambda i: abs(times[i]-target))
    if abs(times[best]-target) > min(0.02, 0.2*dt):
        continue
    speed = observation['vehicle_state']['speed_mps']
    measured = rows[best]['observation']['vehicle_state']['speed_mps']
    aligned.append(dict(time_s=t, aligned_time_s=times[best], speed_mps=speed,
                        predicted_next_speed_mps=predicted[1][3], measured_next_speed_mps=measured,
                        speed_residual_mps=measured-predicted[1][3],
                        commanded_acceleration_mps2=row['control']['acceleration_mps2'],
                        measured_acceleration_mps2=(measured-speed)/(times[best]-t)))
with (destination/'aligned-predictions.csv').open('w', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=list(aligned[0]) if aligned else ['time_s'])
    writer.writeheader()
    writer.writerows(aligned)
braking = [r for r in aligned if r['commanded_acceleration_mps2'] < -0.5 and r['speed_mps'] > 0.1]
summary = dict(run_dir=args.run_dir, aligned_samples=len(aligned), braking_samples=len(braking),
               braking_mean_speed_residual_mps=statistics.mean(r['speed_residual_mps'] for r in braking) if braking else None,
               braking_mean_commanded_acceleration_mps2=statistics.mean(r['commanded_acceleration_mps2'] for r in braking) if braking else None,
               braking_mean_measured_acceleration_mps2=statistics.mean(r['measured_acceleration_mps2'] for r in braking) if braking else None,
               status=report['status'], timing_alignment_tolerance_s=min(0.02,0.2*dt),
               interpretation='Observed residual is not an identified actuator time constant')
(destination/'summary.json').write_text(json.dumps(summary, indent=2))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
figure, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
speeds = [r['observation']['vehicle_state']['speed_mps'] for r in rows]
axes[0].plot(times, speeds, label='Measured speed')
axes[0].plot([r['aligned_time_s'] for r in aligned], [r['predicted_next_speed_mps'] for r in aligned], '--', label='Aligned one-step prediction')
axes[0].set_ylabel('Speed / m/s')
axes[1].plot(times, [r['diagnostic'].get('position_error_m') for r in rows], label='Distance to goal')
axes[1].axhline(manifest['config']['position_tolerance'], linestyle='--', color='red', label='Position tolerance')
axes[1].set_ylabel('Distance / m')
axes[2].plot([r['time_s'] for r in aligned], [r['commanded_acceleration_mps2'] for r in aligned], label='Commanded acceleration')
axes[2].plot([r['time_s'] for r in aligned], [r['measured_acceleration_mps2'] for r in aligned], label='Measured finite difference')
axes[2].set(xlabel='Simulation time / s', ylabel='Acceleration / m/s2')
moving = [t for t, speed in zip(times, speeds) if speed > 0.05]
if moving:
    axes[2].set_xlim(max(times[0], moving[-1]-3), min(times[-1], moving[-1]+1))
for axis in axes:
    axis.legend()
    axis.grid(alpha=0.25)
figure.suptitle('Braking review: prediction, command, feedback and unchanged acceptance condition')
figure.savefig(destination/'braking-review.png', dpi=150)
print(json.dumps(summary, indent=2))
