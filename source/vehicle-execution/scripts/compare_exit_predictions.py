"""Same recorded state and geometry, two candidate prediction policies."""
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from vehicle_execution.control import Config,State,create_controller

out=root/'reports/exit-recovery-20261026/prediction-comparison.json'
if out.exists():raise SystemExit('refuse overwrite')
diagnosis=json.loads((root/'reports/exit-recovery-20261026/diagnosis.json').read_text())
run=root/diagnosis['run_dir'];manifest=json.loads((run/'manifest.json').read_text())
rows=[json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
index=next(i for i,r in enumerate(rows) if r['diagnostic'].get('reference_station_m',-1)>=10)
state=State(**rows[index]['observation']['vehicle_state']);path=manifest['reference_paths'][0]
previous=rows[index-1]['control']['steer_rad'];results={}
for name in ('baseline-curve','baseline-recovery'):
    settings=json.loads((root/'configs'/(name+'.json')).read_text())
    a,steer,diagnostic=create_controller('baseline',settings)(state,path,previous,Config(**manifest['config']),desired_speed_mps=.8)
    results[name]=dict(acceleration_mps2=a,steer_rad=steer,diagnostic=diagnostic)
result=dict(state=rows[index]['observation']['vehicle_state'],previous_steer_rad=previous,results=results,
    interpretation='Same-state algorithm comparison in world frame; physical acceptance is separate')
out.write_text(json.dumps(result,indent=2))
print(json.dumps({name:{'acceleration_mps2':r['acceleration_mps2'],'cost':r['diagnostic']['cost']} for name,r in results.items()}))
