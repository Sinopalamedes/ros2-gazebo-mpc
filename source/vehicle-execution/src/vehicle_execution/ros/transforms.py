"""Apply one measured 3D rigid transform to world z=0 path points; retain x/y."""
import math
import time


def transform_path(points, translation, quaternion, deadline=None, clock=time.monotonic):
    tx, ty, tz = translation
    x, y, z, w = quaternion
    if not all(math.isfinite(v) for v in (*translation, *quaternion)):
        raise ValueError('TF_INVALID_TRANSFORM')
    norm = math.sqrt(x*x+y*y+z*z+w*w)
    if norm < 1e-12:
        raise ValueError('TF_INVALID_TRANSFORM')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    # Same full-quaternion rotation as tf2_geometry_msgs; not a yaw-only shortcut.
    r00, r01 = 1-2*(y*y+z*z), 2*(x*y-z*w)
    r10, r11 = 2*(x*y+z*w), 1-2*(x*x+z*z)
    result = []
    for px, py in points:
        if deadline is not None and clock() >= deadline:
            raise ValueError('MPC_COMPUTE_DEADLINE')
        result.append((r00*px+r01*py+tx, r10*px+r11*py+ty))
    return result
