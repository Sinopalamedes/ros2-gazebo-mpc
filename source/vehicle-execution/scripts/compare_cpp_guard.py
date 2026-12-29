"""Native boundary versus existing Python guard; fixed-seed authoritative behavior comparison."""
from dataclasses import replace
import json
import argparse
import math
from pathlib import Path
import random
import subprocess
from types import SimpleNamespace

from geometry_msgs.msg import Twist
from vehicle_execution.control import Config
from vehicle_execution.ros.actuator_guard import ActuatorGuard

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--label',default='cpp-guard-20261026');options=parser.parse_args()
if Path(options.label).name!=options.label or options.label in ('.','..'):parser.error('label must be a directory name')
out=root/'reports'/options.label
if out.exists():parser.error('report label already exists; choose a new label')
out.mkdir(parents=True,exist_ok=False)
rng=random.Random(4126)
cases=[]
for length,speed,steer in [(1.,1.,.5),(1.2,.3,.4),(1.5,.6,.35)]:
    cfg=Config(wheelbase=length,max_speed=speed,max_steer=steer)
    commands=[[0.,0.,0.,0.,0.,0.],[-.1,0.,0.,0.,0.,0.],[.1,-.01,0.,0.,0.,0.]]
    for v in [0.,.1,speed,speed+1e-9,speed+1e-8]:
        limit=v*math.tan(steer)/length
        for w in [-limit-2e-9,-limit,limit,limit+2e-9]:commands.append([v,w,0.,0.,0.,0.])
    for _ in range(400):
        v=rng.uniform(-.1,speed+.1);w=rng.uniform(-1.,1.)
        extras=[0.]*4
        if rng.random()<.15:extras[rng.randrange(4)]=rng.choice([-1e-12,.01])
        commands.append([v,w]+extras)
    for values in commands:
        outputs=[]
        fake=SimpleNamespace(config=cfg,invalid=0,accepted=0,last_command=0.,expired=False,
                             forward=lambda v,w:outputs.append((v,w)))
        msg=Twist()
        msg.linear.x,msg.angular.z,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y=values
        ActuatorGuard.command(fake,msg)
        cases.append(dict(wheelbase=length,max_speed=speed,max_steer=steer,command=values,
            expected=dict(accepted=fake.accepted==1,speed=outputs[-1][0],yaw_rate=outputs[-1][1])))
process=subprocess.run([str(root/'cpp/build/guard_contract_probe')],input=''.join(json.dumps(c)+'\n' for c in cases),
                       capture_output=True,text=True,check=True)
responses=[json.loads(s) for s in process.stdout.splitlines()]
assert len(responses)==len(cases)
differences=[dict(index=i,input=c,response=r) for i,(c,r) in enumerate(zip(cases,responses)) if c['expected']!=r]
summary=dict(passed=not differences,samples=len(cases),differences=differences,seed=4126,
    reference='Existing Python ActuatorGuard.command, no ROS publisher or Gazebo used for parity')
(out/'parity-input.jsonl').write_text(''.join(json.dumps(c)+'\n' for c in cases))
(out/'parity-result.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary))
raise SystemExit(0 if summary['passed'] else 1)
