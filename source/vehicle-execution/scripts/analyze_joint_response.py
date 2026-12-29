"""Fit joint response on low-speed data, validate at a different speed; no tuning from validation."""
import argparse
import json
import math
from pathlib import Path
import numpy as np


def load(path):
    return [json.loads(s) for s in Path(path).read_text().splitlines()]


def predict(rows, tau):
    # Row's command is applied AFTER its observation; integrate the previous command.
    prediction=[]
    value=None
    for i,row in enumerate(rows):
        f=row['steering_feedback']
        if not f['valid']:
            prediction.append(float('nan'));continue
        if value is None:value=f['equivalent_steer_rad']
        elif i:
            dt=row['sim_time_s']-rows[i-1]['sim_time_s']
            target=rows[i-1]['target_steer_rad']
            value=target+(value-target)*math.exp(-dt/tau) if tau else target
        prediction.append(value)
    return np.asarray(prediction)


def audit(rows,tau):
    actual=np.array([r['steering_feedback'].get('equivalent_steer_rad',np.nan) for r in rows])
    estimated=predict(rows,tau);instant=predict(rows,0)
    good=np.isfinite(actual)&np.isfinite(estimated)&np.isfinite(instant)
    # Moving phases only; include transitions, exclude long stationary/stop phases.
    good &= np.array([1<=r['elapsed_s']<23 for r in rows])
    rms=lambda d:float(np.sqrt(np.mean(d[good]**2)))
    return dict(samples=int(sum(good)),joint_model_rms_rad=rms(estimated-actual),
                instantaneous_rms_rad=rms(instant-actual),
                max_curvature_disagreement_inv_m=max(r['steering_feedback'].get('curvature_disagreement_inv_m',0) for r in rows))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--train',required=True);parser.add_argument('--validation',required=True)
    parser.add_argument('--output',required=True);a=parser.parse_args()
    train,validation=load(a.train),load(a.validation)
    candidates=np.arange(.1,1.51,.01)
    tau=float(min(candidates,key=lambda t:audit(train,float(t))['joint_model_rms_rad']))
    result=dict(train=a.train,validation=a.validation,tau_s=tau,
                training=audit(train,tau),validation_result=audit(validation,tau),
                interpretation='Actual simulated joint response; not real-vehicle identification; fit on 0.3m/s only')
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    (out/'response.json').write_text(json.dumps(result,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(13,7))
    for axrow,rows,label in zip(axes,[train,validation],['Training 0.3 m/s','Validation 0.6 m/s']):
        t=[r['elapsed_s'] for r in rows];actual=[r['steering_feedback'].get('equivalent_steer_rad',np.nan) for r in rows]
        axrow[0].plot(t,[r['target_steer_rad'] for r in rows],label='Command')
        axrow[0].plot(t,actual,label='Measured joints')
        axrow[0].plot(t,predict(rows,tau),'--',label=f'First-order tau={tau:.2f}s')
        axrow[0].set_title(label);axrow[0].set_ylabel('Steering rad');axrow[0].legend()
        axrow[1].plot(t,[r['yaw_rate_rad_s'] for r in rows],label='Measured body yaw rate')
        axrow[1].plot(t,[r['speed_mps']*math.tan(d) if math.isfinite(d) else np.nan for r,d in zip(rows,actual)],label='Bicycle from joints')
        axrow[1].set_ylabel('Yaw rate rad/s');axrow[1].legend()
        for ax in axrow:ax.grid(alpha=.3);ax.set_xlabel('Simulation elapsed s')
    fig.tight_layout();fig.savefig(out/'joint-response.png',dpi=150);plt.close(fig)
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
