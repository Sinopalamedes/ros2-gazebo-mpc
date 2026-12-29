"""Generate bounded test references outside the control-execution source package."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
from vehicle_execution.control import Config, State


def plan(state, goal, cfg):
    """Forward circular arc (straight at zero curvature); reject impossible geometry.

    Local goal must be ahead. This intentionally supports a bounded subset
    of goals rather than silently emitting infeasible sharp corners.
    """
    # 这里只生成控制测试用的直线/前向圆弧参考，不包含避障或全局路径搜索。
    # 先把目标转到当前车体系，再检查是否在前方、曲率是否满足转向限制。
    dx, dy = goal[0] - state.x_m, goal[1] - state.y_m
    c, s = math.cos(state.yaw_rad), math.sin(state.yaw_rad)
    x, y = c * dx + s * dy, -s * dx + c * dy
    if math.hypot(x, y) <= cfg.position_tolerance:
        return [goal]
    if x <= 0:
        raise ValueError("NO_PATH")
    curvature = 2 * y / (x*x + y*y)
    if abs(curvature) > math.tan(cfg.max_steer) / cfg.wheelbase:
        raise ValueError("NO_PATH")
    angle = 2 * math.atan2(y, x)
    length = angle / curvature if abs(curvature) > 1e-9 else x
    count = max(2, math.ceil(length / 0.1))
    points = []
    for i in range(count + 1):
        arc = length * i / count
        lx = math.sin(curvature * arc) / curvature if abs(curvature) > 1e-9 else arc
        ly = (1 - math.cos(curvature * arc)) / curvature if abs(curvature) > 1e-9 else 0
        points.append((state.x_m + c*lx - s*ly, state.y_m + s*lx + c*ly))
    return points


def make_routes(config=None, state=None, targets=None):
    cfg, initial = config or Config(), state or State()
    targets = targets or {'A': (5.0, 0.0), 'B': (5.0, 2.0), 'C': (3.0, 3.0)}
    return {name: plan(initial, goal, cfg) for name, goal in targets.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--config', help='Control configuration JSON, e.g. Xacro output')
    parser.add_argument('--start', type=float, nargs=3, default=[0, 0, 0], metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--goal', type=float, nargs=2, help='Generate one custom test route')
    parser.add_argument('--point-id', default='custom')
    args = parser.parse_args()
    cfg = Config(**json.loads(Path(args.config).read_text(encoding='utf-8'))) if args.config else Config()
    state = State(*args.start)
    if not all(math.isfinite(v) for v in args.start + (args.goal or [])):
        parser.error('start and goal must be finite')
    routes = make_routes(cfg, state, {args.point_id: args.goal} if args.goal else None)
    from vehicle_execution.control_contract import validate_path
    routes = {name: validate_path(points) for name, points in routes.items()}
    document = dict(frame_id='world', routes=routes, generator='test-only straight/arc',
                    initial_state=asdict(state), config=asdict(cfg))
    destination = Path(args.output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(document, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    print(destination)


if __name__ == '__main__':
    main()
