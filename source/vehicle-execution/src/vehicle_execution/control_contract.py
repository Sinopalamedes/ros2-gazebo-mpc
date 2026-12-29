"""Control and reference input contracts; independent of ROS and planning."""
import json
import math
from pathlib import Path

from vehicle_execution.control.model import Config, State
# 内部通信契约，不依赖 ROS：客户端、计算节点与执行监督共享同一套边界校验。


class ControlFailure(ValueError):
    def __init__(self, reason, elapsed, budget, diagnostic=None):
        super().__init__(reason)
        self.diagnostic = dict(diagnostic or {}, control_round_trip_s=elapsed, control_budget_s=budget)


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def failure_timing_evidence(result, received_at, finished_at, request_id):
    """Preserve correlated response timing on failure, never a control authorization.

    Only explicitly named finite nonnegative durations are copied. Reported server
    times are diagnostic claims; they neither validate controls nor prove causation.
    """
    if (not isinstance(result,dict) or result.get('request_id')!=request_id or
            not number(received_at) or not number(finished_at) or not 0<=received_at<=finished_at):
        return {}
    diagnostic=result.get('diagnostic')
    diagnostic=diagnostic if isinstance(diagnostic,dict) else {}
    allowed=('server_elapsed_s','server_queue_and_tf_wait_s','server_tf_lookup_s',
             'server_reference_transform_s','server_controller_s','solve_duration_s')
    timing={key:diagnostic[key] for key in allowed if number(diagnostic.get(key)) and diagnostic[key]>=0}
    return dict(result_received_monotonic_s=received_at,client_receive_to_failure_s=finished_at-received_at,
                received_server_timing=timing)


def validate_desired_speed(value):
    """Optional task speed, m/s; zero means stop and uses the existing stop API."""
    if value is not None and (not number(value) or not 0 < value <= 100):
        raise ValueError('INVALID_ARGUMENT: desired_speed_mps must be in (0,100]')
    return float(value) if value is not None else None


def decode_object(text):
    if not isinstance(text, str) or len(text) > 1_000_000:
        raise ValueError('MPC_INVALID_MESSAGE')
    try:
        value = json.loads(text, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('NONFINITE_JSON')))
    except (ValueError, RecursionError) as error:
        raise ValueError('MPC_INVALID_MESSAGE') from error
    if not isinstance(value, dict):
        raise ValueError('MPC_INVALID_MESSAGE')
    return value


def control_budget(config):
    # 默认 dt=0.1 s 时预算为 80 ms；这是软件等待上限，不是硬实时调度保证。
    # Wall-clock budget, not a hard-real-time guarantee.
    return min(0.2, config.dt * 0.8)


def validate_request(request):
    # 同时限制数值范围、路径长度和预测窗口，避免异常输入制造无界计算负担。
    try:
        identity, stamp = request['request_id'], request['stamp']
        if not isinstance(identity, str) or not 1 <= len(identity) <= 128:
            raise ValueError('identity')
        if not isinstance(stamp, int) or isinstance(stamp, bool) or not 0 < stamp < 2**63:
            raise ValueError('timestamp')
        cfg = Config(**request['config'])
        if cfg.horizon > 200 or cfg.dt > 1:
            raise ValueError('compute bounds')
        state, path = request['state'], request['path']
        if any(not number(state[key]) for key in ('x_m', 'y_m', 'yaw_rad', 'speed_mps')):
            raise ValueError('state')
        if state['speed_mps'] < 0:
            raise ValueError('speed')
        if not isinstance(path, list) or not 1 <= len(path) <= 2048:
            raise ValueError('path length')
        if any(not isinstance(point, (list, tuple)) or len(point) != 2 or
               any(not number(v) or abs(v) > 1e6 for v in point) for point in path):
            raise ValueError('path coordinates')
        if not number(request['previous_steer']) or abs(request['previous_steer']) > cfg.max_steer + 1e-9:
            raise ValueError('previous steer')
        if 'measured_steer' in request and (not number(request['measured_steer']) or abs(request['measured_steer']) > .7):
            raise ValueError('measured steer')
        if not number(request['expires_monotonic_s']):
            raise ValueError('deadline')
        if 'desired_speed_mps' in request:
            validate_desired_speed(request['desired_speed_mps'])
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise ValueError('MPC_INVALID_REQUEST') from error
    return cfg


def validate_control(acceleration, steer, diagnostic, config):
    if not number(acceleration) or not number(steer):
        raise ValueError('NONFINITE_CONTROL')
    if abs(acceleration) > config.max_accel + 1e-9 or abs(steer) > config.max_steer + 1e-9:
        raise ValueError('CONTROL_OUT_OF_BOUNDS')
    if not isinstance(diagnostic, dict):
        raise ValueError('INVALID_DIAGNOSTIC')
    if any(isinstance(v, (int, float)) and not number(v) for v in diagnostic.values()):
        raise ValueError('NONFINITE_DIAGNOSTIC')
    if 'solve_duration_s' in diagnostic and (not number(diagnostic['solve_duration_s']) or diagnostic['solve_duration_s'] < 0):
        raise ValueError('INVALID_SOLVE_DURATION')
    return acceleration, steer, diagnostic


def validate_response(result, identity, stamp, config):
    # ID 和时间戳共同绑定“本次请求、这次观测”，随后再检查输出物理量边界。
    if (result.get('request_id') != identity or type(result.get('stamp')) is not int
            or result.get('stamp') != stamp):
        raise ValueError('MPC_RESPONSE_MISMATCH')
    if 'error' in result:
        raise ValueError(str(result['error']))
    try:
        return validate_control(result['acceleration'], result['steer'], result['diagnostic'], config)
    except (KeyError, TypeError) as error:
        raise ValueError('MPC_INVALID_RESPONSE') from error


# 参考路径、观测和 MPC 消息统一在此校验，不依赖 ROS 或路线生成器。
def validate_path(points, frame_id='world'):
    # 首版只接收 world 下、以米为单位的二维几何路径；速度参考仍由控制器计算。
    if frame_id != 'world':
        raise ValueError('INVALID_ARGUMENT: reference frame must be world')
    if not isinstance(points, (list, tuple)) or not 2 <= len(points) <= 2048:
        raise ValueError('INVALID_ARGUMENT: path requires 2..2048 points')
    result = []
    for point in points:
        if (not isinstance(point, (list, tuple)) or len(point) != 2
                or any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) or abs(v) > 1e6 for v in point)):
            raise ValueError('INVALID_ARGUMENT: invalid path point')
        result.append((float(point[0]), float(point[1])))
    if any(math.dist(a, b) <= 1e-9 for a, b in zip(result, result[1:])):
        raise ValueError('INVALID_ARGUMENT: repeated adjacent points')
    return result


def load_route_document(filename):
    """加载外部参考集合：{frame_id: world, routes: {目标标识: [[x,y], ...]}}。"""
    document = json.loads(Path(filename).read_text(encoding='utf-8'))
    if (not isinstance(document, dict) or document.get('frame_id') != 'world'
            or not isinstance(document.get('routes'), dict) or not document['routes']):
        raise ValueError('INVALID_ARGUMENT: invalid route document')
    routes = {}
    for name, points in document['routes'].items():
        if not isinstance(name, str) or not name or len(name) > 128:
            raise ValueError('INVALID_ARGUMENT: invalid point_id')
        routes[name] = validate_path(points, document['frame_id'])
    speeds=document.get('desired_speeds_mps',{})
    if not isinstance(speeds,dict) or any(name not in routes for name in speeds):
        raise ValueError('INVALID_ARGUMENT: desired speed route names')
    validated={name:validate_desired_speed(value) for name,value in speeds.items()}
    if any(value is None for value in validated.values()):
        raise ValueError('INVALID_ARGUMENT: route desired speed cannot be null')
    return routes,validated


def load_routes(filename):
    """Compatibility loader returning only geometry; metadata is still validated."""
    return load_route_document(filename)[0]


def validated_state(frame, child, stamp_ns, position, quaternion, velocity, previous_stamp=None):
    # 只转换经过校验的观测，不负责刷新健康时间或发布 TF；调用者在成功后再做这些事。
    # 严格递增时间戳用于拒绝重放/重复消息，避免旧数据伪装成持续有效的反馈。
    if frame != 'world' or child != 'rear_axle':
        raise ValueError('OBSERVATION_FRAME_MISMATCH')
    if not isinstance(stamp_ns, int) or isinstance(stamp_ns, bool) or stamp_ns <= 0:
        raise ValueError('OBSERVATION_INVALID_STAMP')
    if previous_stamp is not None and stamp_ns <= previous_stamp:
        raise ValueError('OBSERVATION_NONINCREASING_STAMP')
    if any(not number(v) for v in (*position, *quaternion, *velocity)):
        raise ValueError('OBSERVATION_NONFINITE')
    x, y, z, w = quaternion
    if abs(x*x+y*y+z*z+w*w-1) > 1e-3:
        raise ValueError('OBSERVATION_INVALID_ORIENTATION')
    # 从单位四元数提取平面航向；速度取平面模长，当前执行模型仅支持前向运动。
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return State(position[0], position[1], yaw, math.hypot(velocity[0], velocity[1]))
