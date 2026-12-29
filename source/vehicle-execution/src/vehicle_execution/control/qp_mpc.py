"""线性化运动学约束 MPC：项目构建模型/代价/约束，OSQP求解凸二次规划。"""
from dataclasses import dataclass, asdict
from dataclasses import replace
import math
import time

import numpy as np
import osqp
from scipy import sparse

from .trajectory import PathReference
from vehicle_execution.control_contract import control_budget


@dataclass(frozen=True)
class QpSettings:
    position_weight: float = 20.0
    heading_weight: float = 3.0
    speed_scheduling: int = 1
    high_speed_position_weight: float = 28.0
    high_speed_heading_weight: float = 1.5
    schedule_start_speed_mps: float = 0.3
    schedule_end_speed_mps: float = 0.6
    speed_weight: float = 2.0
    acceleration_weight: float = 0.1
    steering_weight: float = 0.2
    steering_change_weight: float = 1.0
    terminal_multiplier: float = 4.0
    reference_deceleration_ratio: float = 0.5
    stopping_margin_m: float = 0.1
    feedback_delay_margin_s: float = 0.15
    solver_time_limit_s: float = 0.04
    constraint_tolerance: float = 0.0005
    max_iterations: int = 4000
    steering_time_constant_s: float = 0.0  # 0: historical four-state model; >0 requires actual steering.
    prediction_horizon: int = 0  # 0: use shared Config; explicit override is recorded, limited to 60.

    def __post_init__(self):
        for key, value in asdict(self).items():
            if key == 'prediction_horizon' and type(value) is int and 0 <= value <= 60:
                continue
            if key == 'steering_time_constant_s' and type(value) in (int, float) and math.isfinite(value) and value == 0:
                continue
            if key == 'speed_scheduling' and type(value) is int and value in (0, 1):
                continue
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError('INVALID_ARGUMENT: QP settings')
        if not isinstance(self.max_iterations, int):
            raise ValueError('INVALID_ARGUMENT: QP iteration limit')
        if type(self.prediction_horizon) is not int or not 0 <= self.prediction_horizon <= 60:
            raise ValueError('INVALID_ARGUMENT: QP prediction horizon')
        if self.reference_deceleration_ratio > 1:
            raise ValueError('INVALID_ARGUMENT: reference deceleration ratio')
        if type(self.speed_scheduling) is not int or self.speed_scheduling not in (0, 1) or self.schedule_end_speed_mps <= self.schedule_start_speed_mps:
            raise ValueError('INVALID_ARGUMENT: QP speed scheduling')

    def position_heading_weights(self, cfg):
        # Select once per immutable run configuration, never from a failed result
        # or noisy observed speed. Config is part of the workspace cache key.
        blend = (min(1.0, max(0.0, (cfg.max_speed-self.schedule_start_speed_mps) /
                             (self.schedule_end_speed_mps-self.schedule_start_speed_mps)))
                 if self.speed_scheduling else 0.0)
        return (self.position_weight+blend*(self.high_speed_position_weight-self.position_weight),
                self.heading_weight+blend*(self.high_speed_heading_weight-self.heading_weight))


def linearized_model(state, inputs, cfg):
    """Euler自行车模型及一阶Jacobian：z_next=A*z+B*u+c，z=[x,y,yaw,v]，u=[a,delta]。"""
    x, y, yaw, speed = state
    acceleration, steer = inputs
    dt, length = cfg.dt, cfg.wheelbase
    cosine, sine = math.cos(yaw), math.sin(yaw)
    tangent = math.tan(steer)
    a = np.eye(4)
    a[0, 2], a[0, 3] = -speed * sine * dt, cosine * dt
    a[1, 2], a[1, 3] = speed * cosine * dt, sine * dt
    a[2, 3] = tangent * dt / length
    b = np.zeros((4, 2))
    b[2, 1], b[3, 0] = speed * dt / (length * math.cos(steer) ** 2), dt
    next_state = np.array([x + speed * cosine * dt, y + speed * sine * dt,
                           yaw + speed * tangent * dt / length, speed + acceleration * dt])
    return a, b, next_state - a @ state - b @ inputs


def linearized_actuator_model(state, inputs, cfg, tau):
    """z=[x,y,yaw,v,actual_delta], u=[a,target_delta]; exact first-order steering decay."""
    base_a, base_b, base_c = linearized_model(state[:4], [inputs[0], state[4]], cfg)
    a, b = np.eye(5), np.zeros((5, 2))
    a[:4, :4] = base_a
    a[2, 4] = base_b[2, 1]
    b[3, 0] = cfg.dt
    alpha = -math.expm1(-cfg.dt/tau)
    a[4, 4], b[4, 1] = 1-alpha, alpha
    # The linearization residual includes the steering derivative contribution.
    return a, b, np.r_[base_c, 0.0]


class QpMpc:
    def __init__(self, settings=None):
        self.settings = settings or QpSettings()
        self.previous_controls = None  # 仅作为下一次优化初值，绝不作为失败时的执行指令。
        self.last_prediction = None
        self.last_controls = None
        self.workspace = None
        self.solver = None

    def _workspace(self, cfg):
        """固定稀疏结构只建一次；显式保留Jacobian中当前为零的项，避免更新时改变稀疏模式。"""
        key = (cfg, self.settings)
        if self.workspace is not None and self.workspace['key'] == key:
            self.workspace_reused = True
            return self.workspace
        self.workspace_reused = False
        self.solver = None
        self.previous_controls = None
        n = cfg.horizon
        d = 5 if self.settings.steering_time_constant_s else 4
        nx, nu = d*(n+1), 2*n
        total, neq = nx+nu, nx
        rows, columns, values = [], [], []
        def add(row, column, value):
            rows.append(row)
            columns.append(column)
            values.append(value)
            return len(values)-1
        for i in range(d):
            add(i, i, 1.0)
        a_indices, b_indices = [], []
        for k in range(n):
            for i in range(d):
                add(d*(k+1)+i, d*(k+1)+i, 1.0)
            a_indices.append([[add(d*(k+1)+i, d*k+j, 0.0) for j in range(d)] for i in range(d)])
            b_indices.append([[add(d*(k+1)+i, nx+2*k+j, 0.0) for j in range(2)] for i in range(d)])
        for i in range(nu):
            add(neq+i, nx+i, 1.0)
        for k in range(n):
            add(neq+nu+k, d*(k+1)+3, 1.0)
            add(neq+nu+n+k, nx+2*k+1, 1.0)
            if k:
                add(neq+nu+n+k, nx+2*(k-1)+1, -1.0)
        # 用唯一编号计算COO到CSC的数据槽位映射，随后只更新数值，不重建矩阵。
        matrix = sparse.coo_matrix((np.arange(1, len(values)+1, dtype=float), (rows, columns)),
                                   shape=(neq+nu+2*n, total)).tocsc()
        order = matrix.data.astype(int)-1
        inverse = np.empty_like(order)
        inverse[order] = np.arange(len(order))
        matrix.data = np.asarray(values)[order]
        position_weight, heading_weight = self.settings.position_heading_weights(cfg)
        state_weights = [position_weight, position_weight, heading_weight, self.settings.speed_weight]
        if d == 5:
            state_weights.append(self.settings.steering_weight)
        diagonal = np.r_[np.tile(state_weights, n+1),
                          np.tile([self.settings.acceleration_weight, self.settings.steering_weight], n)]
        diagonal[nx-d:nx] *= self.settings.terminal_multiplier
        difference = matrix[neq+nu+n:, :]
        p = sparse.triu(2*(sparse.diags(diagonal) + self.settings.steering_change_weight*difference.T@difference), format='csc')
        bounds = np.tile([cfg.max_accel, cfg.max_steer], n)
        rate = cfg.steer_rate*cfg.dt
        lower = np.r_[np.zeros(neq), -bounds, np.zeros(n), np.full(n, -rate)]
        upper = np.r_[np.zeros(neq), bounds, np.full(n, cfg.max_speed), np.full(n, rate)]
        self.workspace = dict(key=key, p=p, matrix=matrix, diagonal=diagonal, lower=lower, upper=upper,
                              a_indices=inverse[np.asarray(a_indices)], b_indices=inverse[np.asarray(b_indices)])
        return self.workspace

    def build_problem(self, state, path, previous_steer, cfg, measured_steer=None):
        if self.settings.prediction_horizon:
            cfg = replace(cfg, horizon=self.settings.prediction_horizon)
        if cfg.horizon > 60:
            raise ValueError('QP_UNSUPPORTED_HORIZON')
        reference, feedforward, error = PathReference(path).horizon(
            state, cfg, self.settings.reference_deceleration_ratio,
            self.settings.stopping_margin_m, self.settings.feedback_delay_margin_s)
        n = cfg.horizon
        d = 5 if self.settings.steering_time_constant_s else 4
        if d == 5:
            if (measured_steer is None or isinstance(measured_steer, bool) or not math.isfinite(measured_steer)
                    or abs(measured_steer) > .7):
                raise ValueError('QP_ACTUAL_STEERING_REQUIRED')
            reference = np.column_stack([reference, np.r_[feedforward[:,1], feedforward[-1,1]]])
        nx, nu = d * (n + 1), 2 * n
        total = nx + nu
        workspace = self._workspace(cfg)
        constraints = workspace['matrix']
        desired = np.r_[reference.ravel(), feedforward.ravel()]
        q = -2*workspace['diagonal']*desired
        q[nx+1] -= 2*self.settings.steering_change_weight*previous_steer
        lower, upper = workspace['lower'], workspace['upper']
        initial = [state.x_m, state.y_m, state.yaw_rad, state.speed_mps]
        if d == 5:
            initial.append(measured_steer)
        lower[:d] = upper[:d] = initial
        for k in range(n):
            a, b, c = (linearized_actuator_model(reference[k], feedforward[k], cfg, self.settings.steering_time_constant_s)
                       if d == 5 else linearized_model(reference[k], feedforward[k], cfg))
            constraints.data[workspace['a_indices'][k]] = -a
            constraints.data[workspace['b_indices'][k]] = -b
            lower[d*(k+1):d*(k+2)] = upper[d*(k+1):d*(k+2)] = c
        lower[nx+nu+n] = previous_steer-cfg.steer_rate*cfg.dt
        upper[nx+nu+n] = previous_steer+cfg.steer_rate*cfg.dt
        guess = desired.copy()
        if self.previous_controls is not None and self.previous_controls.shape == (n, 2):
            guess[nx:] = np.vstack([self.previous_controls[1:], self.previous_controls[-1]]).ravel()
        return workspace['p'], q, constraints, lower, upper, guess, error

    def __call__(self, state, path, previous_steer, cfg, measured_steer=None):
        if self.settings.prediction_horizon:
            cfg = replace(cfg, horizon=self.settings.prediction_horizon)
        started = time.perf_counter()
        budget = control_budget(cfg)
        try:
            if (not all(math.isfinite(v) for v in asdict(state).values()) or not math.isfinite(previous_steer)
                    or abs(previous_steer) > cfg.max_steer + 1e-9):
                raise ValueError('QP_INVALID_STATE')
            p, q, a, lower, upper, guess, error = self.build_problem(state, path, previous_steer, cfg, measured_steer)
            prepared = time.perf_counter()
            remaining = budget - (time.perf_counter() - started)
            if remaining <= 0:
                raise ValueError('QP_PREPARATION_TIMEOUT')
            if self.solver is None:
                self.solver = osqp.OSQP()
                self.solver.setup(P=p, q=q, A=a, l=lower, u=upper, verbose=False,
                                  eps_abs=1e-6, eps_rel=1e-6, max_iter=self.settings.max_iterations,
                                  time_limit=min(self.settings.solver_time_limit_s, remaining),
                                  warm_starting=True, polishing=False)
            else:
                self.solver.update(q=q, Ax=a.data, l=lower, u=upper)
                self.solver.update_settings(time_limit=min(self.settings.solver_time_limit_s, remaining))
            solver = self.solver
            updated = time.perf_counter()
            solver.warm_start(x=guess)
            result = solver.solve(raise_error=False)
            # 不把精度不足、不可行、迭代上限或超时的返回向量当作可执行解。
            if result.info.status_val != 1:
                raise ValueError('QP_' + result.info.status.upper().replace(' ', '_'))
            solution = result.x
            if solution is None or not np.all(np.isfinite(solution)):
                raise ValueError('QP_NONFINITE_SOLUTION')
            evaluated = a @ solution
            violation = max(0.0, float(np.max(lower - evaluated)), float(np.max(evaluated - upper)))
            if violation > self.settings.constraint_tolerance:
                raise ValueError('QP_CONSTRAINT_VIOLATION')
            if time.perf_counter() - started >= budget:
                raise ValueError('QP_CONTROL_TIMEOUT')
            d = 5 if self.settings.steering_time_constant_s else 4
            nx = d * (cfg.horizon + 1)
            prediction = solution[:nx].reshape(-1, d)
            self.last_prediction = prediction[:, :4].copy()
            self.last_controls = solution[nx:].reshape(-1, 2).copy()
            self.previous_controls = self.last_controls.copy()
            raw_accel, raw_steer = self.last_controls[0]
            # 仅清除求解容差范围内的首步边界误差；明显越界已在上方拒绝。
            acceleration = float(np.clip(raw_accel, -cfg.max_accel, cfg.max_accel))
            rate = cfg.steer_rate * cfg.dt
            steer = float(np.clip(raw_steer, max(-cfg.max_steer, previous_steer - rate),
                                  min(cfg.max_steer, previous_steer + rate)))
            return acceleration, steer, dict(
                solver_status='solved', controller_backend='qp', qp_objective=float(result.info.obj_val),
                solve_duration_s=time.perf_counter() - started, qp_solve_time_s=float(result.info.solve_time),
                qp_build_time_s=prepared-started, qp_update_time_s=updated-prepared,
                qp_workspace_reused=int(self.workspace_reused),
                qp_iterations=int(result.info.iter), qp_primal_residual=float(result.info.prim_res),
                qp_dual_residual=float(result.info.dual_res), constraint_violation=violation,
                numerical_projection=max(abs(acceleration-raw_accel), abs(steer-raw_steer)),
                reference_error_m=error, prediction_frame='controller_input',
                controller_settings=asdict(self.settings), solver_version=osqp.__version__,
                effective_position_weight=self.settings.position_heading_weights(cfg)[0],
                effective_heading_weight=self.settings.position_heading_weights(cfg)[1],
                prediction_state_dimension=d,
                prediction_horizon=cfg.horizon,
                predicted_actual_steer_rad=prediction[:,4].tolist() if d == 5 else [],
                predicted_states=self.last_prediction.tolist(), control_sequence=self.last_controls.tolist())
        except Exception as error:
            self.previous_controls = None
            self.last_prediction = self.last_controls = None
            self.solver = None
            if isinstance(error, (ValueError, RuntimeError)):
                raise
            raise ValueError('QP_SOLVER_ERROR: ' + type(error).__name__) from error
