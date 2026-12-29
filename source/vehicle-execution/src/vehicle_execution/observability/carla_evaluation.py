"""Versioned offline metrics; does not change control or success gates.

P95 uses nearest rank. Endpoint overshoot is positive terminal-tangent offset,
restricted to the last one metre of projected route progress. It is a geometric
diagnostic, not a claim of road-boundary or collision safety.
"""
import argparse
import json
import math
from pathlib import Path

from vehicle_execution.control.metrics import project_path


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('NONFINITE_OR_INVALID_METRIC_INPUT')
    return value


def p95(values):
    return sorted(values)[math.ceil(.95*len(values))-1] if values else None


def evaluate(path, samples, dt):
    if finite(dt) <= 0 or len(path) < 2:
        raise ValueError('INVALID_EVALUATION_GEOMETRY_OR_PERIOD')
    for point in path:
        if len(point) != 2:
            raise ValueError('INVALID_POINT')
        for value in point:
            finite(value)
    project_path(*path[0], path)  # Reject entirely degenerate geometry.
    segments = [(a, b) for a, b in zip(path, path[1:]) if a != b]
    a, goal = segments[-1]
    norm = math.dist(a, goal)
    tangent = [(goal[i]-a[i])/norm for i in (0, 1)]
    length = sum(math.dist(a, b) for a, b in segments)
    gaps, solves, overshoots = [], [], []
    final_offset = final_error = None
    for row in samples:
        x, y = (finite(row['state'][key]) for key in ('x_m', 'y_m'))
        station, gap, _ = project_path(x, y, path)
        gaps.append(gap)
        solve = finite(row['solve_s'])
        if solve < 0:
            raise ValueError('NEGATIVE_SOLVE_TIME')
        solves.append(solve)
        final_offset = (x-goal[0])*tangent[0]+(y-goal[1])*tangent[1]
        final_error = math.hypot(x-goal[0], y-goal[1])
        if station >= max(0., length-1.):
            overshoots.append(max(0., final_offset))
    return dict(metric_version='carla-evaluation-v1', samples=len(gaps),
                cross_track_rms_m=math.sqrt(sum(v*v for v in gaps)/len(gaps)) if gaps else None,
                cross_track_p95_m=p95(gaps), cross_track_max_m=max(gaps, default=None),
                final_position_error_m=final_error, final_longitudinal_offset_m=final_offset,
                terminal_overshoot_max_m=max(overshoots, default=0.) if gaps else None,
                solve_p95_s=p95(solves), solve_max_s=max(solves, default=None),
                solve_deadline_s=dt, solve_deadline_misses=sum(v > dt for v in solves))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    data = json.loads(args.result.read_text(encoding='utf-8'))
    report = evaluate(data['reference_world_rear_axle_m'], data['samples'], data['profile']['control']['dt'])
    report.update(source=str(args.result.resolve()), source_status=data['status'])
    # Exclusive creation preserves both failed runs and prior metric reports.
    with args.output.open('x', encoding='utf-8') as handle:
        json.dump(report, handle, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
