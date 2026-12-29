"""Native FCS-MPC versus original Python numerical oracle, including tie and trajectory cases."""
from dataclasses import asdict
import argparse
import json
import math
from pathlib import Path
import random
import statistics
import time

from vehicle_execution.control import Config,State,advance
from vehicle_execution.control.mpc import control
from vehicle_execution.control.native import NativeBaseline

root=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser();p.add_argument('--label',required=True);a=p.parse_args()
    out=root/'reports'/a.label;out.mkdir(parents=True,exist_ok=False)
    native=NativeBaseline(root/'cpp/build/libvehicle_baseline_core.so');rng=random.Random(2718)
    cases=[];results=[];python_times=[];cpp_times=[]
    for i in range(512):
        cfg=Config(dt=rng.choice([.05,.1,.2]),wheelbase=rng.choice([.8,1.,1.2]),horizon=rng.choice([5,15,30]),max_speed=rng.choice([.3,.6,1.]))
        state=State(rng.uniform(-1,1),rng.uniform(-1,1),rng.uniform(-math.pi,math.pi),rng.uniform(0,cfg.max_speed))
        path=[[j*.1,rng.uniform(-.3,.3)+.05*j] for j in range(rng.choice([2,20,51]))]
        cases.append((state,path,rng.uniform(-cfg.max_steer,cfg.max_steer),cfg))
    for speed in (0.,.3,.5,1.):
        cases.append((State(speed_mps=speed),[[i*.1,0.] for i in range(51)],0.,Config()))
        cases.append((State(speed_mps=speed),[[0.,0.]],0.,Config()))
    for i,(state,path,previous,cfg) in enumerate(cases):
        started=time.perf_counter();py=control(state,path,previous,cfg);python_times.append(time.perf_counter()-started)
        started=time.perf_counter();cpp=native(state,path,previous,cfg);cpp_times.append(time.perf_counter()-started)
        delta=max(abs(py[0]-cpp[0]),abs(py[1]-cpp[1]));cost_delta=abs(py[2]['cost']-cpp[2]['cost'])
        result=dict(index=i,control_delta=delta,cost_delta=cost_delta,passed=delta<1e-12 and cost_delta<=1e-9*max(1.,abs(py[2]['cost'])))
        results.append(result)
    replays=[]
    for sign in (-1,1):
        cfg=Config(max_speed=.6);path=[[2*math.sin(i*.02),sign*2*(1-math.cos(i*.02))] for i in range(61)]
        states=[State(),State()];previous=[0.,0.];maximum=0.
        for step in range(120):
            for j,controller in enumerate([control,native]):
                acceleration,delta,_=controller(states[j],path,previous[j],cfg)
                states[j]=advance(states[j],acceleration,delta,cfg);previous[j]=delta
            maximum=max(maximum,max(abs(a-b) for a,b in zip(asdict(states[0]).values(),asdict(states[1]).values())))
        replays.append(dict(sign=sign,steps=120,max_state_delta=maximum,passed=maximum<1e-9))
    summary=dict(passed=all(r['passed'] for r in results) and all(r['passed'] for r in replays),samples=len(results),seed=2718,
        max_control_delta=max(r['control_delta'] for r in results),max_cost_delta=max(r['cost_delta'] for r in results),
        differences=[r for r in results if not r['passed']],replays=replays,
        local_call_timing=dict(python_median_ms=statistics.median(python_times)*1000,cpp_median_ms=statistics.median(cpp_times)*1000,
                              interpretation='Same-process algorithm microbenchmark including ctypes conversion; not ROS or real-time acceptance'))
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    (out/'inputs.jsonl').write_text(''.join(json.dumps(dict(state=asdict(s),path=path,previous_steer=prev,config=asdict(cfg)))+'\n' for s,path,prev,cfg in cases))
    (out/'results.json').write_text(json.dumps(results,indent=2))
    print(json.dumps(summary,indent=2));raise SystemExit(0 if summary['passed'] else 1)


if __name__=='__main__':main()
