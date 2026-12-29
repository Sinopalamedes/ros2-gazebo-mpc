"""Compare native internal request validation against the current Python contract."""
import argparse
import copy
from dataclasses import asdict
import json
import random
from pathlib import Path
import subprocess
import time
from vehicle_execution.control import Config,State
from vehicle_execution.control_contract import validate_request


def main():
    p=argparse.ArgumentParser();p.add_argument('--label',required=True);a=p.parse_args()
    root=Path(__file__).resolve().parents[1];out=root/'reports'/a.label;out.mkdir(exist_ok=False)
    base=dict(request_id='valid',stamp=10000000000,state=asdict(State()),config=asdict(Config()),
              path=[[0.,0.],[3.,0.]],previous_steer=0.,expires_monotonic_s=time.monotonic()+.08)
    cases=[base];rng=random.Random(4626)
    for value in (None,.05,.8,1.5,100,0,-1,101,True,'0.5'):
        case=copy.deepcopy(base);case['desired_speed_mps']=value;cases.append(case)
    for _ in range(150):
        r=copy.deepcopy(base);r['config']=asdict(Config(dt=rng.choice([.05,.1,.2]),horizon=rng.choice([1,15,60,200]),max_speed=rng.choice([.3,.6,1.])))
        r['state']=asdict(State(rng.uniform(-3,3),rng.uniform(-3,3),rng.uniform(-4,4),rng.uniform(0,1)))
        cases.append(r)
    for key in base:
        r=copy.deepcopy(base);del r[key];cases.append(r)
    for key in ('dt','max_steer','max_speed','horizon'):
        for value in (-1,0,True,'1',None):
            r=copy.deepcopy(base);r['config'][key]=value;cases.append(r)
    for value in (15.,201,True):
        r=copy.deepcopy(base);r['config']['horizon']=value;cases.append(r)
    for value in (-1,0,True,1.5,2**63,2**64):
        r=copy.deepcopy(base);r['stamp']=value;cases.append(r)
    for value in ('','a'*129,'车'*128,'🚗'*128):
        r=copy.deepcopy(base);r['request_id']=value;cases.append(r)
    for value in ([],[[0]],[[0,1,2]],[[1e6+1,0]],[[True,0]],[[0,0]]*2049):
        r=copy.deepcopy(base);r['path']=value;cases.append(r)
    for value in (-.01,True,None):
        r=copy.deepcopy(base);r['state']['speed_mps']=value;cases.append(r)
    for value in (.8,True,None):
        r=copy.deepcopy(base);r['measured_steer']=value;cases.append(r)
    r=copy.deepcopy(base);r['config']={};cases.append(r)
    r=copy.deepcopy(base);r['config']['unknown']=1;cases.append(r)
    expected=[]
    for r in cases:
        try:cfg=validate_request(r);expected.append(dict(valid=True,config=asdict(cfg)))
        except ValueError:expected.append(dict(valid=False))
    process=subprocess.run([str(root/'cpp/build/request_contract_probe')],input=''.join(json.dumps(r)+'\n' for r in cases),capture_output=True,text=True,check=True)
    actual=[json.loads(s) for s in process.stdout.splitlines()];assert len(actual)==len(expected)
    differences=[dict(index=i,input=cases[i],python=e,native=v) for i,(e,v) in enumerate(zip(expected,actual))
                 if e['valid']!=v['valid'] or (e['valid'] and e['config']!=v['config'])]
    result=dict(passed=not differences,samples=len(cases),differences=differences,seed=4626,
        scope='Required fields, config defaults/types/bounds, Unicode identity length; native JSON decoding is separately bounded')
    (out/'inputs.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in cases));(out/'summary.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)


if __name__=='__main__':main()
