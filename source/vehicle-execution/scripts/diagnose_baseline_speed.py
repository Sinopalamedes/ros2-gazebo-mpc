"""Controlled sampling experiment, no ROS and no claims about physical response."""
import json
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from vehicle_execution.control import Config, State
from vehicle_execution.control.mpc import control

out = root/'reports/speed-tracking-iteration-20261026/sampling-before.json'
if out.exists():
    raise SystemExit('refuse overwrite')
records = []
for spacing in (.05, .1, .2, 1.):
    path = [[i*spacing, 0.] for i in range(round(20/spacing)+1)]
    for speed in (0., .3, .6, 1.):
        acceleration, steer, diagnostic = control(State(x_m=2., speed_mps=speed), path, 0., Config())
        records.append(dict(spacing_m=spacing, actual_speed_mps=speed,
                            acceleration_mps2=acceleration, steer_rad=steer, diagnostic=diagnostic))
out.write_text(json.dumps(records, indent=2))
print(json.dumps([{k: r[k] for k in ('spacing_m', 'actual_speed_mps', 'acceleration_mps2')} for r in records]))
