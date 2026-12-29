"""Development-only parameter comparisons with measured steering lag; not Gazebo acceptance."""
from dataclasses import asdict
import json
import math
from pathlib import Path
import argparse
import numpy as np
from vehicle_execution.control import Config, State, advance
from vehicle_execution.control.qp_mpc import QpMpc,QpSettings
from vehicle_execution.control.metrics import project_path


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);args=parser.parse_args()
    out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    profiles=[('four_state',QpSettings()),('dynamic_default',QpSettings(steering_time_constant_s=1.01))]
    for pos,heading in [(40,1.5),(60,1.5),(40,3),(60,3),(40,6),(40,10),(20,6),(28,6)]:
        profiles.append((f'dynamic_{pos}_{heading}',QpSettings(position_weight=pos,heading_weight=heading,
            speed_scheduling=0,steering_time_constant_s=1.01)))
    for horizon in (25,30):
        profiles.append((f'dynamic_h{horizon}',QpSettings(steering_time_constant_s=1.01,prediction_horizon=horizon)))
    results=[]
    for name,settings in profiles:
        for speed,offset in [(.3,.25),(.3,-.25),(.6,.25),(.6,-.25)]:
            cfg=Config(max_speed=speed);state=State();actual=previous=0.;controller=QpMpc(settings)
            path=[[i*.1,offset] for i in range(51)];rows=[];error=None
            for step in range(int(5/speed/cfg.dt)+30):
                try:
                    a,delta,d=controller(state,path,previous,cfg,measured_steer=actual)
                except ValueError as e:error=str(e);break
                next_actual=delta+(actual-delta)*math.exp(-cfg.dt/1.01)
                state=advance(state,a,(actual+next_actual)/2,cfg)
                actual,previous=next_actual,delta
                rows.append(dict(state=asdict(state),command=delta,actual=actual,error=project_path(state.x_m,state.y_m,path)[1]))
                if math.hypot(state.x_m-5,state.y_m-offset)<.2 and state.speed_mps<.05:break
            result=dict(profile=name,speed=speed,offset=offset,settings=asdict(settings),samples=len(rows),failure=error,
                rms_m=float(np.sqrt(np.mean([r['error']**2 for r in rows]))) if rows else None,
                max_m=max((r['error'] for r in rows),default=None),final_state=asdict(state))
            results.append(result)
            (out/f'{name}-{speed}-{offset}.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            (out/'summary.json').write_text(json.dumps(results,indent=2))
            print(json.dumps({k:v for k,v in result.items() if k not in ('settings','final_state')}),flush=True)


if __name__=='__main__':main()
