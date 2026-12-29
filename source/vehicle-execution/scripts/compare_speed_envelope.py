"""Read-only same-geometry reference comparison; does not claim plant results."""
import json
from pathlib import Path
import sys
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from vehicle_execution.control import State,Config
from vehicle_execution.control.speed_reference import curve_speed_limit
from generate_transition_route import generate


def main():
    output=root/'reports/speed-envelope-20261026/reference-comparison.json'
    if output.exists():raise SystemExit('refuse overwrite')
    path=generate()['routes']['T'];cfg=Config();rows=[]
    for i in range(401):
        state=State(x_m=i/100)
        old=curve_speed_limit(state,path,cfg,.1,1.01)[0]
        new=curve_speed_limit(state,path,cfg,.1,1.01,'braking_envelope')[0]
        rows.append(dict(station_m=i/100,window_mps=old,envelope_mps=new))
    delta=lambda key:max(abs(b[key]-a[key]) for a,b in zip(rows,rows[1:]))
    result=dict(scope='algorithm reference only, same original transition geometry',spacing_m=.01,
        never_above_old=all(r['envelope_mps']<=r['window_mps']+1e-12 for r in rows),
        earlier_reduction=any(r['envelope_mps']<r['window_mps']-.01 for r in rows),
        max_adjacent_window_delta_mps=delta('window_mps'),max_adjacent_envelope_delta_mps=delta('envelope_mps'),rows=rows)
    output.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='rows'}))


if __name__=='__main__':main()
