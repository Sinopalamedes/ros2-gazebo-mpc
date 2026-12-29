"""Standalone audit plots from measured Gazebo records, retaining failed cases."""
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

directory=root/'reports/control-quality-20261026-final'
final=json.loads((directory/'summary.json').read_text())
before=json.loads((root/'reports/control-quality-20261026-physical/summary.json').read_text())
after=json.loads((root/'reports/control-quality-20261026-physical-repeat/summary.json').read_text())
groups=[('Before plugin fix',next(r for r in before if r['case']=='offset_qp'),'tab:red'),
        ('Final controller / fixed plugin',next(r for r in after if r['case']=='offset_qp'),'tab:blue')]
figure,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
for label,record,color in groups:
    rows=[json.loads(s) for s in (root/record['run_dir']/'trajectory.jsonl').read_text().splitlines()]
    states=[r['observation']['vehicle_state'] for r in rows]
    times=[r['observation']['sim_time_s']-rows[0]['observation']['sim_time_s'] for r in rows]
    axes[0,0].plot([s['x_m'] for s in states],[s['y_m'] for s in states],label=label,color=color)
    axes[0,1].plot(times,[r['diagnostic']['cross_track_error_m'] for r in rows],label=label,color=color)
    axes[1,0].plot(times,[r['control']['steer_rad'] for r in rows],label=label+' command',color=color)
    axes[1,0].plot(times,[s['yaw_rad'] for s in states],label=label+' measured yaw',color=color,linestyle='--')
axes[0,0].plot([0,5],[.25,.25],'k--',label='Reference polyline')
axes[0,0].set(xlabel='x / m',ylabel='y / m',title='Measured trajectories; failed run retained')
axes[0,1].set(xlabel='Elapsed simulation time / s',ylabel='Segment distance / m',title='Tracking error')
axes[1,0].set(xlabel='Elapsed simulation time / s',ylabel='Angle / rad',title='Command sign versus measured heading')
for backend,color in [('baseline','tab:green'),('qp','tab:blue')]:
    rows=[]
    for check in final['matrix_checks']:
        if check['case'].startswith('normal') and check['group']==backend+'-final':
            rows.extend(json.loads(s) for s in (root/check['run_dir']/'trajectory.jsonl').read_text().splitlines())
    values=sorted(r['diagnostic']['control_round_trip_s']*1000 for r in rows if 'control_round_trip_s' in r['diagnostic'])
    axes[1,1].plot(values,[100*(i+1)/len(values) for i in range(len(values))],label=backend,color=color)
axes[1,1].axvline(80,color='red',linestyle='--',label='Unchanged 80 ms budget')
axes[1,1].set(xlabel='End-to-end round trip / ms',ylabel='Cumulative samples / %',title='Finite local timing samples')
for axis in axes.flat:
    axis.grid(alpha=.25)
    axis.legend(fontsize=8)
figure.suptitle('Control quality review: physics mismatch, recovery and bounded timing')
figure.savefig(directory/'quality-review.png',dpi=150)
print(directory/'quality-review.png')
