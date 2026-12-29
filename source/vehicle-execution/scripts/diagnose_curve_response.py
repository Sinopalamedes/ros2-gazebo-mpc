"""Causal recorded steering/yaw-rate comparison, not a new physics experiment."""
import json
import math
from pathlib import Path

root=Path(__file__).resolve().parents[1]
out=root/'reports/curve-control-20261026/response-before.json'
if out.exists():raise SystemExit('refuse overwrite')
stage=json.loads((root/'reports/speed-tracking-acceptance-20261026/summary.json').read_text())
result=[]
for item in stage['results']:
    if item['case'] not in ('1-A','1-B','1-C'):continue
    rows=[json.loads(line) for line in (root/item['run_dir']/'trajectory.jsonl').read_text().splitlines()]
    records=[]
    for row in rows:
        d=row['diagnostic'];state=row['observation']['vehicle_state'];feedback=d.get('steering_feedback',{})
        if not feedback.get('valid') or not .2<=row['observation']['sim_time_s']<=3:continue
        command=row['control']['steer_rad'];actual=feedback['equivalent_steer_rad'];v=state['speed_mps']
        records.append(dict(time_s=row['observation']['sim_time_s'],speed_mps=v,command_steer_rad=command,
            actual_steer_rad=actual,error_rad=command-actual,yaw_rate_rad_s=d['measured_yaw_rate_rad_s'],
            command_model_yaw_rate=v*math.tan(command),actual_model_yaw_rate=v*math.tan(actual),
            lateral_error_m=d['cross_track_error_m'],heading_error_rad=d['heading_error_rad']))
    def rms(key):return math.sqrt(sum(r[key]**2 for r in records)/len(records))
    result.append(dict(case=item['case'],run_dir=item['run_dir'],samples=len(records),
        steering_gap_rms_rad=rms('error_rad'),max_lateral_m=max(r['lateral_error_m'] for r in records),
        command_model_yaw_rate_rms_error=math.sqrt(sum((r['command_model_yaw_rate']-r['yaw_rate_rad_s'])**2 for r in records)/len(records)),
        actual_model_yaw_rate_rms_error=math.sqrt(sum((r['actual_model_yaw_rate']-r['yaw_rate_rad_s'])**2 for r in records)/len(records)),records=records))
out.write_text(json.dumps(result,indent=2))
print(json.dumps([{k:v for k,v in item.items() if k!='records'} for item in result]))
