"""Local curvature-aware speed objective for an already supplied path.

v * |curvature| * response_time approximates heading travelled while steering
responds. Its configured budget is a conservative design heuristic, not a
guaranteed heading-error bound or a tire/vehicle safety limit.
"""
import math
from .metrics import project_path


def curve_speed_limit(state, path, cfg, heading_budget_rad, response_s, profile='window'):
    if profile not in ('window', 'braking_envelope'):
        raise ValueError('INVALID_ARGUMENT: curve speed profile')
    for value in (heading_budget_rad, response_s):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError('INVALID_ARGUMENT: curve speed settings')
    if heading_budget_rad >= math.pi/2:
        raise ValueError('INVALID_ARGUMENT: curve heading budget')
    # Remove consecutive duplicates before forming three-point curvature.
    points=[]
    for point in path:
        if not points or math.dist(points[-1],point)>1e-9:
            points.append(point)
    if len(points)<2:
        raise ValueError('INVALID_ARGUMENT: nonzero path required')
    stations=[0.]
    for a,b in zip(points,points[1:]):
        stations.append(stations[-1]+math.dist(a,b))
    station=project_path(state.x_m,state.y_m,points)[0]
    # Look ahead far enough to account for response plus nominal deceleration.
    lookahead=cfg.max_speed*response_s+cfg.max_speed**2/(2*cfg.max_accel)
    maximum=0.
    envelope=cfg.max_speed
    for i in range(1,len(points)-1):
        if stations[i+1]<station:
            continue
        if profile=='window' and stations[i-1]>station+lookahead:
            continue
        a,b,c=points[i-1:i+2]
        denominator=math.dist(a,b)*math.dist(b,c)*math.dist(c,a)
        if denominator<=1e-15:
            raise ValueError('INVALID_ARGUMENT: degenerate curvature')
        cross=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        curvature=2*abs(cross)/denominator
        if stations[i-1]<=station+lookahead:
            maximum=max(maximum,curvature)
        if profile=='braking_envelope' and curvature>=1e-9:
            local=min(cfg.max_speed,heading_budget_rad/(response_s*curvature))
            # Reach the old window's cap BEFORE its support enters that window.
            # v² <= v_curve² + 2*a*d is a reference envelope, not a guarantee
            # that the real actuator achieves nominal max_accel deceleration.
            available=max(0.,stations[i-1]-station-lookahead)
            envelope=min(envelope,math.sqrt(local*local+2*cfg.max_accel*available))
    limit=cfg.max_speed if maximum<1e-9 else min(cfg.max_speed,heading_budget_rad/(response_s*maximum))
    window_limit=limit
    if profile=='braking_envelope':limit=min(limit,envelope)
    return limit, dict(curve_curvature_inv_m=maximum,curve_speed_limit_mps=limit,
                       curve_speed_profile=profile,curve_window_limit_mps=window_limit,
                       curve_heading_budget_rad=heading_budget_rad,steering_response_s=response_s,
                       curve_lookahead_m=lookahead)
