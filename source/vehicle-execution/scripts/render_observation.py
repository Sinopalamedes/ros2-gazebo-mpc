"""Export measured trajectory and speed from one recorded Gazebo run."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
from vehicle_execution.control import Config, State
from generate_test_routes import plan

parser = argparse.ArgumentParser()
parser.add_argument('--run-dir', required=True)
parser.add_argument('--output', default='reports/observable-mvp-20261025/result.png')
args = parser.parse_args()
directory = root / args.run_dir
manifest = json.loads((directory / 'manifest.json').read_text())
report = json.loads((directory / 'report.json').read_text())
rows = [json.loads(line) for line in (directory / 'trajectory.jsonl').read_text().splitlines()]
target = manifest['targets'][manifest['action_plan'][0]]
# 新运行直接绘制实际提交的参考；只对没有保存路径的历史报告使用旧测试生成器。
reference = (manifest['reference_paths'][0] if manifest.get('reference_paths') else
             plan(State(**manifest['initial_state']), target, Config(**manifest['config'])))
states = [row['observation']['vehicle_state'] for row in rows]
fig, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
axes[0].plot([p[0] for p in reference], [p[1] for p in reference], color='green', linewidth=3, label='Reference')
axes[0].plot([s['x_m'] for s in states], [s['y_m'] for s in states], '--', color='deepskyblue', linewidth=2, label='Measured Gazebo')
axes[0].scatter(*target, color='darkorange', marker='x', s=100, label='Goal')
axes[0].scatter(states[-1]['x_m'], states[-1]['y_m'], color='blue', s=30, label='Verified stop')
axes[0].set(xlabel='World x / m', ylabel='World y / m', title='Reference vs actual trajectory')
axes[0].axis('equal')
axes[1].plot([r['observation']['sim_time_s'] for r in rows], [s['speed_mps'] for s in states], color='deepskyblue')
axes[1].set(xlabel='Simulation time / s', ylabel='Measured speed / m/s', title='Measured speed and final stop')
error = ((states[-1]['x_m']-target[0])**2 + (states[-1]['y_m']-target[1])**2)**0.5
fig.suptitle(f"{report['status']['state']} / {report['status']['reason_code']} | goal error {error:.3f} m | stop verified: {report['stop_verified']}")
for ax in axes:
    ax.grid(alpha=0.25)
axes[0].legend()
destination = root / args.output
destination.parent.mkdir(exist_ok=True, parents=True)
fig.savefig(destination, dpi=160)
print(destination)
