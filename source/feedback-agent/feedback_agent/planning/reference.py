"""Validated, externally prepared geometric references, not a path search planner.

World frame, rear axle, metres. Collision checking, forward feasibility and
curvature limits need a later vehicle/map-aware planner and independent tests.
"""
import json
import math
from pathlib import Path


def validate_reference(points, frame_id="world"):
    if frame_id != "world" or not isinstance(points, (list, tuple)) or not 2 <= len(points) <= 2048:
        raise ValueError("INVALID_REFERENCE")
    result = []
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError("INVALID_REFERENCE")
        if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1e6 for v in point):
            raise ValueError("INVALID_REFERENCE")
        result.append([float(v) for v in point])
    if any(math.dist(a, b) <= 1e-9 for a, b in zip(result, result[1:])):
        raise ValueError("INVALID_REFERENCE")
    return result


class ReferenceCatalog:
    def __init__(self, routes, frame_id="world"):
        if not isinstance(routes, dict) or not routes:
            raise ValueError("REFERENCE_REQUIRED")
        self._routes = {}
        for point_id, points in routes.items():
            if not isinstance(point_id, str) or not 1 <= len(point_id) <= 128:
                raise ValueError("INVALID_REFERENCE")
            self._routes[point_id] = validate_reference(points, frame_id)

    @classmethod
    def load(cls, filename):
        document = json.loads(Path(filename).read_text(encoding="utf-8"))
        return cls(document["routes"], document["frame_id"])

    def reference(self, point_id, observation):
        if point_id not in self._routes:
            raise ValueError("REFERENCE_REQUIRED")
        if observation.get("validity") != "valid" or observation.get("frame_id") != "world":
            raise ValueError("STALE_OBSERVATION")
        points = self._routes[point_id]
        state = observation["vehicle_state"]
        if any(type(state.get(key)) not in (int, float) or not math.isfinite(state[key])
               for key in ("x_m", "y_m", "yaw_rad")):
            raise ValueError("INVALID_OBSERVATION")
        # Fixed references must begin at the current pose. No unchecked joining
        # segment is silently invented for a second target or after a failure.
        if math.dist((state["x_m"], state["y_m"]), points[0]) > 0.2:
            raise ValueError("REFERENCE_START_MISMATCH")
        heading = math.atan2(points[1][1] - points[0][1], points[1][0] - points[0][0])
        if abs(math.remainder(heading - state["yaw_rad"], 2 * math.pi)) > 0.35:
            raise ValueError("REFERENCE_HEADING_MISMATCH")
        return [list(point) for point in points]
