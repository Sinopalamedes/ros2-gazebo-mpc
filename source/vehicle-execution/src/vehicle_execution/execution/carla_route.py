"""Explicit captured-route replay, in world/right-handed rear-axle metres.

Geometry validation is not a collision or road-legality certificate.
"""
from copy import deepcopy
import hashlib
import json
import math


def _digest(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False,
                                    separators=(',', ':')).encode()).hexdigest()


def verify_map(opendrive, expected=None):
    digest = hashlib.sha256(opendrive.encode('utf-8')).hexdigest()
    if expected is not None and digest != expected:
        raise ValueError('MAP_CONTENT_MISMATCH')
    return digest


def capture_route(map_name, points, start_yaw):
    if not isinstance(map_name, str) or not map_name or not 2 <= len(points) <= 2000:
        raise ValueError('INVALID_ROUTE')
    values = [start_yaw]
    for point in points:
        if len(point) != 2:
            raise ValueError('INVALID_ROUTE_POINT')
        values.extend(point)
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError('INVALID_ROUTE_NUMBER')
    gaps = [math.dist(a, b) for a, b in zip(points, points[1:])]
    if any(not 0 < gap <= 2.5 for gap in gaps) or sum(gaps) > 100:
        raise ValueError('INVALID_ROUTE_SPACING_OR_LENGTH')
    data = dict(version='carla-route-v1', frame='world-rear-axle-right-handed',
                map=map_name, points=deepcopy(points), start_yaw_rad=start_yaw)
    return dict(data, sha256=_digest(data))


def replay_route(route, map_name, state):
    if any(not math.isfinite(value) for value in (state.x_m, state.y_m, state.yaw_rad)):
        raise ValueError('INVALID_REPLAY_START_STATE')
    expected = capture_route(route['map'], route['points'], route['start_yaw_rad'])
    if route != expected or map_name != route['map']:
        raise ValueError('ROUTE_IDENTITY_MISMATCH')
    if math.dist([state.x_m, state.y_m], route['points'][0]) > .05:
        raise ValueError('REPLAY_START_POSITION_MISMATCH')
    delta = state.yaw_rad-route['start_yaw_rad']
    if abs(math.atan2(math.sin(delta), math.cos(delta))) > .05:
        raise ValueError('REPLAY_START_HEADING_MISMATCH')
    return deepcopy(route['points'])
