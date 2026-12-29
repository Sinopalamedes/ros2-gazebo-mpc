"""Opt-in CARLA cruise adapter. All uncertain states preserve braking."""
import math


def should_coast(*, acceleration, speed, target, limit, remaining, max_accel,
                 running, pending, override, solver):
    values=(acceleration,speed,target,limit,remaining,max_accel)
    if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values):
        return False
    if limit<=0 or max_accel<=0 or speed<0 or target<=0:
        return False
    return bool(running and not pending and not override and solver=='finite_candidates_optimal'
                and acceleration<0 and target>=limit*.99 and target<=limit
                and target<=speed<=target+.08
                and remaining>max(2.,speed*speed/(2*max_accel)+.5))
