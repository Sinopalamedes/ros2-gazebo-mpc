"""跟踪参考预处理：投影与弧长插值，不搜索或生成车辆行驶路线。"""
import math
import numpy as np

from vehicle_execution.control_contract import validate_path
from .metrics import project_path


class PathReference:
    def __init__(self, points):
        self.points = np.asarray(validate_path(points), dtype=float)
        self.segments = np.diff(self.points, axis=0)
        lengths = np.linalg.norm(self.segments, axis=1)
        self.stations = np.r_[0.0, np.cumsum(lengths)]
        self.length = float(self.stations[-1])
        # 以真实弧长作自变量，不依赖原路径点的采样密度。
        derivative = np.gradient(self.points, self.stations, axis=0)
        self.headings = np.unwrap(np.arctan2(derivative[:, 1], derivative[:, 0]))
        self.curvatures = np.gradient(self.headings, self.stations)

    def project(self, x, y):
        """最近线段投影；自交路线的进度歧义不属于首片支持范围。"""
        station, error, _ = project_path(x, y, self.points)
        return station, error

    def sample(self, station):
        station = float(np.clip(station, 0.0, self.length))
        return np.array([np.interp(station, self.stations, self.points[:, 0]),
                         np.interp(station, self.stations, self.points[:, 1]),
                         np.interp(station, self.stations, self.headings)])

    def horizon(self, state, cfg, deceleration_ratio=1.0, stop_margin_m=0.08, delay_margin_s=0.0):
        """由几何参考构造临时控制参考；正式上层速度/时间轨迹留待下一阶段。"""
        station, error = self.project(state.x_m, state.y_m)
        references, inputs = [], []
        speed = state.speed_mps
        for step in range(cfg.horizon + 1):
            pose = self.sample(station)
            # 将连续参考航向放到实测航向附近，避免 +/-pi 跳变成为巨大误差。
            if not references:
                pose[2] = state.yaw_rad + math.atan2(math.sin(pose[2] - state.yaw_rad),
                                                    math.cos(pose[2] - state.yaw_rad))
            else:
                pose[2] = references[-1][2] + math.atan2(math.sin(pose[2] - references[-1][2]),
                                                        math.cos(pose[2] - references[-1][2]))
            references.append(np.r_[pose, speed])
            if step == cfg.horizon:
                break
            # 服务制动参考预留反馈/执行响应余量；不是已辨识的执行器动力学模型。
            remaining = max(0.0, self.length - station - stop_margin_m - speed * delay_margin_s)
            target = min(cfg.max_speed, math.sqrt(2 * cfg.max_accel * deceleration_ratio * remaining))
            next_speed = np.clip(target, max(0.0, speed - cfg.max_accel * cfg.dt),
                                 speed + cfg.max_accel * cfg.dt)
            curvature = float(np.interp(station, self.stations, self.curvatures))
            delta = np.clip(math.atan(cfg.wheelbase * curvature), -cfg.max_steer, cfg.max_steer)
            inputs.append([(next_speed - speed) / cfg.dt, delta])
            station = min(self.length, station + (speed + next_speed) * cfg.dt / 2)
            speed = float(next_speed)
        return np.asarray(references), np.asarray(inputs), error
