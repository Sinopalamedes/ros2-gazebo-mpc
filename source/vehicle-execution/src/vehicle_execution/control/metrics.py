"""Shared tracking metrics on the input polyline; standard library only.

Distance is unsigned Euclidean distance to the closest clamped segment. At a
corner/tie the first segment wins. Heading is that segment's tangent, wrapped
to [-pi, pi]. These monitoring definitions do not change arrival supervision.
"""
import math

METRIC_VERSION = 'polyline-segment-v1'


def project_path(x, y, points):
    """Return (arc station, distance, tangent heading) for a validated path."""
    best, station = None, 0.0
    for start, end in zip(points, points[1:]):
        dx, dy = end[0]-start[0], end[1]-start[1]
        squared = dx*dx+dy*dy
        if squared <= 0:
            continue
        ratio = max(0.0, min(1.0, ((x-start[0])*dx+(y-start[1])*dy)/squared))
        gap = math.hypot(x-start[0]-ratio*dx, y-start[1]-ratio*dy)
        if best is None or gap < best[1]:
            best = (station+ratio*math.sqrt(squared), gap, math.atan2(dy, dx))
        station += math.sqrt(squared)
    if best is None:
        raise ValueError('INVALID_ARGUMENT: path has no segment')
    return best


def tracking_error(state, points):
    station, gap, heading = project_path(state.x_m, state.y_m, points)
    return dict(metric_version=METRIC_VERSION, reference_station_m=station,
                cross_track_error_m=gap,
                heading_error_rad=math.atan2(math.sin(state.yaw_rad-heading), math.cos(state.yaw_rad-heading)))


def tracking_summary(rows):
    samples = [r['diagnostic']['cross_track_error_m'] for r in rows
               if 'cross_track_error_m' in r.get('diagnostic', {})]
    return dict(metric_version=METRIC_VERSION, tracking_samples=len(samples),
                lateral_rms_m=math.sqrt(sum(v*v for v in samples)/len(samples)) if samples else None,
                max_cross_track_error_m=max(samples) if samples else None)
