"""Offline nominal FCS-baseline metrics; never changes the controller.

Speed reference is reconstructed from mpc.py, not a timed trajectory. Signed
terminal error uses the last nonzero segment tangent in the world frame.
"""
import math


def summarize(rows, path, config):
    if len(path) < 2 or not rows:
        raise ValueError('nonempty observations and a path segment required')
    end = path[-1]
    start = next((p for p in reversed(path[:-1]) if p != end), None)
    if start is None:
        raise ValueError('nonzero terminal segment required')
    length = math.hypot(end[0]-start[0], end[1]-start[1])
    tangent = ((end[0]-start[0])/length, (end[1]-start[1])/length)
    errors, cruise, projections = [], [], []
    stopping_samples = 0
    speeds = []
    for row in rows:
        state = row['observation']['vehicle_state']
        x, y, speed = (state[k] for k in ('x_m', 'y_m', 'speed_mps'))
        if not all(math.isfinite(v) for v in (x, y, speed)):
            raise ValueError('nonfinite observation')
        speeds.append(speed)
        gap = math.hypot(x-end[0], y-end[1])
        reference = row.get('diagnostic', {}).get('target_speed_mps')
        if reference is None:
            reference = min(config['max_speed'], math.sqrt(2*config['max_accel']*max(0, gap-.08)))
        if not math.isfinite(reference) or not 0 <= reference <= config['max_speed']+1e-9:
            raise ValueError('invalid speed reference')
        # Only successful control samples have the algorithm's speed objective.
        # Supervisory stopping/dwell samples are not speed-tracking samples.
        if gap <= config.get('position_tolerance', .2):
            stopping_samples += 1
        if (gap > config.get('position_tolerance', .2)
                and row.get('diagnostic', {}).get('solver_status') == 'finite_candidates_optimal'):
            errors.append(speed-reference)
            # Exclude launch and braking: reference at speed cap, actual >=80% cap.
            if reference >= config['max_speed']-1e-9 and speed >= .8*config['max_speed']:
                cruise.append(speed-reference)
        projections.append((x-end[0])*tangent[0]+(y-end[1])*tangent[1])
    def rms(values):
        return math.sqrt(sum(v*v for v in values)/len(values)) if values else None
    return dict(metric_version='baseline-longitudinal-v1', observation_samples=len(rows),
                speed_samples=len(errors), supervisory_stop_samples=stopping_samples, speed_rms_mps=rms(errors),
                speed_max_abs_mps=max(map(abs, errors)) if errors else None,
                cruise_samples=len(cruise), cruise_rms_mps=rms(cruise),
                cruise_max_abs_mps=max(map(abs, cruise)) if cruise else None,
                terminal_signed_error_m=projections[-1],
                terminal_abs_error_m=abs(projections[-1]),
                max_overshoot_m=max(0., max(projections)),
                final_speed_mps=abs(speeds[-1]))
