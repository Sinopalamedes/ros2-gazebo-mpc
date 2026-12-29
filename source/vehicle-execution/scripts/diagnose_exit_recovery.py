"""Recorded exit decision/next-response audit, not a new simulation."""
import json
import math
from pathlib import Path

root=Path(__file__).resolve().parents[1]
out=root/'reports/exit-recovery-20261026/diagnosis.json'
if out.exists():raise SystemExit('refuse overwrite')
stage=json.loads((root/'reports/desired-speed-20261026-final/summary.json').read_text())
failed=next(r for r in stage['results'] if r['case']=='transition_left_0.8')
run=root/failed['run_dir'];rows=[json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
samples=[];residuals=[]
for i,row in enumerate(rows[:-1]):
    d=row['diagnostic']
    if not 10<=d.get('reference_station_m',-1)<=11:continue
    state=row['observation']['vehicle_state'];following=rows[i+1]
    delta=following['observation']['sim_time_s']-row['observation']['sim_time_s']
    residual=following['observation']['vehicle_state']['speed_mps']-d['command_linear_mps']
    if abs(delta-.1)<.02:residuals.append(residual)
    samples.append(dict(time_s=row['observation']['sim_time_s'],state=state,
        target_mps=d['target_speed_mps'],algorithm_acceleration=d['algorithm_acceleration_mps2'],
        applied_acceleration=d['applied_acceleration_mps2'],command_mps=d['command_linear_mps'],
        next_actual_mps=following['observation']['vehicle_state']['speed_mps'],aligned_delta_s=delta,
        candidate_costs=d['candidate_costs'],steering_feedback=d.get('steering_feedback')))
result=dict(run_dir=failed['run_dir'],phase=failed['phases']['after'],samples=samples,
    aligned_response_samples=len(residuals),next_response_rms_mps=math.sqrt(sum(r*r for r in residuals)/len(residuals)),
    interpretation='Recorded next ~0.1s response follows sent command; does not prove all transport issues absent')
out.write_text(json.dumps(result,indent=2))
print(json.dumps({k:v for k,v in result.items() if k!='samples'}))
