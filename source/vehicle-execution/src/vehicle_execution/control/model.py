"""车辆状态、配置和自行车运动学模型，供 MPC 预测与便携开发仿真使用。

Units: m, s, rad. State reference: rear axle, world frame. Candidate
thresholds are engineering defaults, not an approved acceptance baseline.
"""
from dataclasses import asdict, dataclass
# 数学层不依赖 ROS：Gazebo 模式用它预测运动，便携开发模式也用它模拟运动。
# 单位统一为 m、s、rad；实际车辆状态必须由外部观测更新，不能用预测值替代。
import math


@dataclass(frozen=True)
class Config:
    # dt 是控制/预测步长，horizon 是预测步数；默认预测窗口为 0.1 × 15 = 1.5 s。
    # 这些参数是开发候选值，不代表已经冻结的车辆验收指标。
    dt: float = 0.1
    wheelbase: float = 1.0
    max_steer: float = 0.5
    steer_rate: float = 0.8
    max_accel: float = 1.0
    max_speed: float = 1.0
    position_tolerance: float = 0.2
    stop_speed: float = 0.05
    dwell: float = 0.5
    timeout: float = 60.0
    no_progress: float = 8.0
    horizon: int = 15
    observation_max_age: float = 1.0

    def __post_init__(self):
        for key, value in asdict(self).items():
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"INVALID_ARGUMENT: {key}")
        if self.max_steer >= math.pi / 2 or not isinstance(self.horizon, int):
            raise ValueError("INVALID_ARGUMENT: steering or horizon")


@dataclass
class State:
    # 默认描述 world 坐标系下的后轴中心；MPC 转到车体系后使用局部状态。
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    speed_mps: float = 0.0


def distance(state, goal):
    return math.hypot(state.x_m - goal[0], state.y_m - goal[1])


def advance(state, accel, steer, cfg):
    # 自行车运动学模型：steer 是前轮转角，不是车身角速度。
    # 用平均速度和区间中点朝向近似积分，返回新对象，不修改传入的状态。
    v = min(cfg.max_speed, max(0.0, state.speed_mps + accel * cfg.dt))
    average = (state.speed_mps + v) / 2
    yaw_delta = average * math.tan(steer) / cfg.wheelbase * cfg.dt
    return State(state.x_m + average * math.cos(state.yaw_rad + yaw_delta / 2) * cfg.dt,
                 state.y_m + average * math.sin(state.yaw_rad + yaw_delta / 2) * cfg.dt,
                 state.yaw_rad + yaw_delta, v)


def advance_steering_lag(state, accel, command_steer, actual_steer, cfg, response_s):
    """Predict with measured initial steer and first-order actuator response.

    Returns vehicle state and predicted actual steer. Neither is a measurement.
    """
    if not math.isfinite(response_s) or response_s<=0:
        raise ValueError('INVALID_STEERING_RESPONSE')
    next_steer=actual_steer+(command_steer-actual_steer)*(-math.expm1(-cfg.dt/response_s))
    return advance(state,accel,(actual_steer+next_steer)/2,cfg),next_steer


