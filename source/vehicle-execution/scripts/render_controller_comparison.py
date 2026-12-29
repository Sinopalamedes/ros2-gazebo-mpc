"""Export measured development-plant trajectories and comparison metrics, including failures."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--report-dir', required=True)
args = parser.parse_args()
directory = root / args.report_dir
results = json.loads((directory/'comparison.json').read_text())
names = list(dict.fromkeys(r['case'] for r in results))
figure, axes = plt.subplots(2, 3, figsize=(15, 8), constrained_layout=True)
table = ['| Case | Controller | Status | RMS m | Max m | Mean speed m/s | Final error m | Solve P95 ms |',
         '|---|---|---|---:|---:|---:|---:|---:|']
for axis, name in zip(axes.flat, names):
    for result in (r for r in results if r['case'] == name):
        run = root / result['run_dir']
        manifest = json.loads((run/'manifest.json').read_text())
        rows = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
        if result['controller'] == 'baseline':
            path = manifest['reference_paths'][0]
            axis.plot([p[0] for p in path], [p[1] for p in path], '--', color='gray', label='Reference')
        states = [row['observation']['vehicle_state'] for row in rows]
        label = f"{result['controller']}: {result['status']['state']}; mean v={result['mean_speed_mps']:.2f}"
        axis.plot([s['x_m'] for s in states], [s['y_m'] for s in states], label=label)
        table.append(f"| {name} | {result['controller']} | {result['status']['state']} | "
                     f"{result['lateral_rms_m']:.4f} | {result['lateral_max_m']:.4f} | "
                     f"{result['mean_speed_mps']:.3f} | {result['final_position_error_m']:.4f} | "
                     f"{(result['solve_p95_s'] or 0)*1000:.2f} |")
    axis.set(title=name, xlabel='x / m', ylabel='y / m', aspect='equal')
    axis.grid(alpha=0.25)
    axis.legend(fontsize=7)
figure.suptitle('Development plant only; identical limits do not imply identical actual speed')
figure.savefig(directory/'controller-trajectories.png', dpi=150)
(directory/'metrics.md').write_text('\n'.join(table)+'\n', encoding='utf-8')
print(directory/'controller-trajectories.png')
