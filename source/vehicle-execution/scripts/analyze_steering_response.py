"""Estimate effective low-speed steering response from measured yaw, not joint feedback.

The fitted lag conflates tire/contact response, steering servo, sampling and
transport. It is a diagnostic model with held-out evaluation, not identification
of a physical actuator or proof of causation.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import statistics

root = Path(__file__).resolve().parents[1]


def samples(directory):
    manifest = json.loads((directory/'manifest.json').read_text())
    rows = [json.loads(s) for s in (directory/'trajectory.jsonl').read_text().splitlines()]
    result = []
    for current, following in zip(rows,rows[1:]):
        a,b = current['observation'],following['observation']
        dt = b['sim_time_s']-a['sim_time_s']
        v = (a['vehicle_state']['speed_mps']+b['vehicle_state']['speed_mps'])/2
        if not .05<=dt<=.2 or v<.15:
            continue
        delta = b['vehicle_state']['yaw_rad']-a['vehicle_state']['yaw_rad']
        yaw_rate = math.atan2(math.sin(delta),math.cos(delta))/dt
        result.append(dict(time_s=(a['sim_time_s']+b['sim_time_s'])/2,
                           effective_steer_rad=math.atan(manifest['config']['wheelbase']*yaw_rate/v),
                           command_steer_rad=current['control']['steer_rad']))
    return result


def evaluate(data,lag,tau):
    if len(data)<3:
        raise ValueError('Insufficient moving samples')
    times = [r['time_s'] for r in data]
    predicted = data[0]['effective_steer_rad']
    errors=[]
    for previous,current in zip(data,data[1:]):
        index=max(0,bisect.bisect_right(times,previous['time_s']-lag)-1)
        command=data[index]['command_steer_rad']
        dt=current['time_s']-previous['time_s']
        predicted=command if tau==0 else command+(predicted-command)*math.exp(-dt/tau)
        errors.append((predicted-current['effective_steer_rad'])**2)
    return math.sqrt(statistics.mean(errors))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train',required=True)
    parser.add_argument('--holdout',required=True)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    train,holdout=samples(root/args.train),samples(root/args.holdout)
    scores=[(evaluate(train,lag/20,tau/20),lag/20,tau/20) for lag in range(7) for tau in range(1,31)]
    score,lag,tau=min(scores)
    result=dict(train_run=args.train,holdout_run=args.holdout,train_samples=len(train),holdout_samples=len(holdout),
                effective_lag_s=lag,effective_time_constant_s=tau,train_rms_rad=score,
                instantaneous_train_rms_rad=evaluate(train,0,0),holdout_rms_rad=evaluate(holdout,lag,tau),
                instantaneous_holdout_rms_rad=evaluate(holdout,0,0),
                limitation='Inferred from yaw/speed; no steering joint feedback; not physical actuator identification')
    output=root/args.output
    output.mkdir(parents=True,exist_ok=False)
    (output/'summary.json').write_text(json.dumps(result,indent=2))
    (output/'train-samples.json').write_text(json.dumps(train,indent=2))
    (output/'holdout-samples.json').write_text(json.dumps(holdout,indent=2))
    print(json.dumps(result))


if __name__=='__main__':
    main()
