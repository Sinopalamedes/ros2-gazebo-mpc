"""Offline longitudinal diagnostics; not new success gates."""
import math
from .carla_evaluation import finite


def speed_quality(samples,limit,stop_speed):
    if finite(limit)<=0 or finite(stop_speed)<=0:raise ValueError('INVALID_LIMIT')
    errors=[];overspeeds=[];speeds=[];previous=None;low_since=None;last=None
    for row in samples:
        t=finite(row['sim_time_s']);v=finite(row['state']['speed_mps'])
        if v<0 or (previous is not None and t<=previous):raise ValueError('INVALID_SAMPLE')
        previous=last=t
        speeds.append(v)
        target=row['diagnostics']['target_speed_mps']
        remaining=finite(row['diagnostics']['remaining_distance_m'])
        if target is not None:
            finite(target)
            overspeeds.append(max(0.,v-target))
            if t>=5 and target>=.99*limit and remaining>2:
                errors.append(v-target)
        if v<=stop_speed:
            if low_since is None:low_since=t
        else:low_since=None
    return dict(metric_version='carla-speed-v1',cruise_samples=len(errors),
                cruise_error_mean_mps=sum(errors)/len(errors) if errors else None,
                cruise_error_rms_mps=math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
                peak_overspeed_mps=max(overspeeds,default=None),
                peak_target_speed_excess_mps=max(overspeeds,default=None),
                peak_configured_limit_excess_mps=max((max(0.,v-limit) for v in speeds),default=None),
                speed_peak_mps=max(speeds,default=None),
                cruise_peak_overspeed_mps=max((max(0.,e) for e in errors),default=None),
                terminal_low_speed_duration_s=last-low_since if low_since is not None else 0.)
