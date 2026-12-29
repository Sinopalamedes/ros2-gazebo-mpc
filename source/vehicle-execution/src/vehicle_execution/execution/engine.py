"""Local contract facade and explicit simulation stepping."""
from dataclasses import asdict
import copy
import json
import hashlib
import math
from pathlib import Path
import time
import uuid
import platform

from vehicle_execution.control import Config, State, advance, control, distance
from vehicle_execution.control_contract import validate_control, validate_path, validate_desired_speed
from vehicle_execution.control.metrics import tracking_error,project_path

TERMINAL = {"succeeded", "failed", "cancelled", "timed_out", "interrupted"}


class Execution:
    # 执行监督层，不依赖 ROS：管理一个活动动作，并检查进展、故障与停稳证据。
    def __init__(self, targets=None, config=None, routes=None, route_speeds=None, *, goal_brake_radius_m=None,progress_mode='radial'):
        self.config = config or Config()
        if progress_mode not in ('radial','route_arc'):raise ValueError('INVALID_PROGRESS_MODE')
        self.progress_mode=progress_mode
        self.goal_brake_radius_m=self.config.position_tolerance if goal_brake_radius_m is None else goal_brake_radius_m
        if isinstance(self.goal_brake_radius_m,bool) or not isinstance(self.goal_brake_radius_m,(int,float)) or not math.isfinite(self.goal_brake_radius_m) or not 0<self.goal_brake_radius_m<=self.config.position_tolerance:
            raise ValueError('INVALID_GOAL_BRAKE_RADIUS')
        self.targets = targets or {"A": (5.0, 0.0), "B": (5.0, 2.0), "C": (3.0, 3.0)}
        for goal in self.targets.values():
            if len(goal) != 2 or any(not math.isfinite(v) for v in goal):
                raise ValueError("INVALID_ARGUMENT")
        self.routes = {name: validate_path(points) for name, points in (routes or {}).items()}
        self.route_speeds = {name:validate_desired_speed(value) for name,value in (route_speeds or {}).items()}
        if any(name not in self.routes or value is None for name,value in self.route_speeds.items()):
            raise ValueError('INVALID_ARGUMENT: route speed metadata')
        for name, points in self.routes.items():
            if name not in self.targets or math.dist(points[-1], self.targets[name]) > 1e-6:
                raise ValueError("INVALID_ARGUMENT: route endpoint differs from target")
        self.run_id = uuid.uuid4().hex
        self.episode_id = uuid.uuid4().hex
        self.state = State()
        self.sim_time = 0.0
        self.actions = {}
        self.requests = {}
        self.active = None
        self.events = []
        self.steer = 0.0
        self._fault = None
        self.valid = True
        self.received_monotonic_s = time.monotonic()
        self._sequence = 0
        self.backend = "development_plant"
        self.initial_state = asdict(self.state)
        # 控制器可替换：便携模式直接调用 core.control；ROS 模式注入 MpcClient。
        self.controller = control
        self.controller_name = 'baseline'
        self.controller_settings = {}
        # Opt-in mathematical gateway only; default/ROS behavior is unchanged.
        self.motion_interlock = None

    def _episode(self, episode):
        if episode != self.episode_id:
            raise ValueError("INVALID_ARGUMENT: old episode")

    def _request(self, request_id, content, operation):
        # 请求幂等：同一 ID、同一内容返回原结果；同一 ID 换内容则拒绝。
        if not isinstance(request_id, str) or not request_id:
            raise ValueError("INVALID_ARGUMENT")
        if request_id in self.requests:
            old, result = self.requests[request_id]
            if old != content:
                raise ValueError("REQUEST_CONFLICT")
            return copy.deepcopy(result)
        result = operation()
        self.requests[request_id] = (content, copy.deepcopy(result))
        return copy.deepcopy(result)

    def observe(self, episode_id):
        self._episode(episode_id)
        return {"run_id": self.run_id, "episode_id": self.episode_id,
                "contract_version": "0.1", "observation_id": f"obs-{self._sequence}",
                "sim_time_s": self.sim_time, "received_monotonic_s": self.received_monotonic_s,
                "frame_id": "world", "vehicle_state": asdict(self.state),
                "validity": "valid" if self._fresh() else "invalid", "source_refs": [self.backend]}

    def _fresh(self):
        return self.valid and time.monotonic() - self.received_monotonic_s <= self.config.observation_max_age

    def navigate_to(self, request_id, episode_id, point_id, desired_speed_mps=None):
        # Compatibility entry: select an externally injected reference, never generate one.
        speed = self.route_speeds.get(point_id) if desired_speed_mps is None else desired_speed_mps
        return self._start_path(request_id, episode_id, point_id, None, 'world', 'navigate_to', speed)

    def follow_path(self, request_id, episode_id, point_id, points, frame_id='world', desired_speed_mps=None):
        # 上层对接入口：提交 world 下的二维几何路径，单位为米。
        # 新目标标识由路径终点建立；已有标识的终点不可被静默修改。
        path = validate_path(points, frame_id)
        return self._start_path(request_id, episode_id, point_id, path, frame_id, 'follow_path', desired_speed_mps)

    def _start_path(self, request_id, episode_id, point_id, points, frame_id, operation, desired_speed_mps=None):
        self._episode(episode_id)
        desired_speed_mps=validate_desired_speed(desired_speed_mps)
        if desired_speed_mps is not None and (self.controller_name not in ('baseline','stanley')
                or not getattr(self.controller,'supports_desired_speed',True)):
            raise ValueError('DESIRED_SPEED_REQUIRES_PYTHON_BASELINE')
        if not isinstance(point_id, str) or not point_id or len(point_id) > 128:
            raise ValueError("INVALID_ARGUMENT: point_id")
        def start():
            if point_id not in self.targets and points is None:
                raise ValueError("UNKNOWN_TARGET")
            if not self._fresh():
                raise ValueError("STALE_OBSERVATION")
            if self.active:
                raise ValueError("BUSY")
            if points is None and point_id not in self.routes:
                raise ValueError("REFERENCE_REQUIRED")
            path = validate_path(points if points is not None else self.routes[point_id], frame_id)
            if point_id in self.targets and math.dist(path[-1], self.targets[point_id]) > 1e-6:
                raise ValueError("INVALID_ARGUMENT: path endpoint differs from target")
            self.targets[point_id] = path[-1]
            action_id = uuid.uuid4().hex
            self.actions[action_id] = {"action_id": action_id, "state": "accepted", "reason_code": None,
                "progress": 0.0, "evidence_refs": [], "sim_time_s": self.sim_time, "goal_verified": False,
                "point_id": point_id, "path": path, "desired_speed_mps":desired_speed_mps, "started": self.sim_time,
                "last_progress": self.sim_time, "best_distance": distance(self.state, path[-1]),
                "initial_distance": distance(self.state, path[-1]),"best_station_m":0.,
                "settled_since": None, "pending": None,"goal_braking":False}
            self.active = action_id
            self._event("accepted", action_id)
            return {"action_id": action_id, "state": "accepted"}
        signature = (operation, episode_id, point_id, frame_id, points, desired_speed_mps)
        return self._request(request_id, signature, start)

    def get_action(self, episode_id, action_id):
        self._episode(episode_id)
        if action_id not in self.actions:
            raise ValueError("INVALID_ARGUMENT: unknown action")
        action = self.actions[action_id]
        return copy.deepcopy({key: action[key] for key in ("action_id", "state", "reason_code", "progress", "evidence_refs", "sim_time_s", "goal_verified")})

    def cancel_action(self, request_id, episode_id, action_id):
        # pending 表示“准备以该原因结束”；收到取消请求不等于车辆已经停稳。
        self._episode(episode_id)
        def cancel():
            self.get_action(episode_id, action_id)
            action = self.actions[action_id]
            if action["state"] not in TERMINAL:
                action["pending"] = ("cancelled", "CANCEL_REQUESTED")
                self._event("cancel_requested", action_id)
            return {"action_id": action_id, "state": "cancel_requested" if action["state"] not in TERMINAL else action["state"]}
        return self._request(request_id, ("cancel", episode_id, action_id), cancel)

    def stop_vehicle(self, request_id, episode_id):
        self._episode(episode_id)
        def stop():
            if self.active:
                self.actions[self.active]["pending"] = ("cancelled", "STOP_REQUESTED")
            self._stop_requested = True
            return {"state": "stop_requested"}
        return self._request(request_id, ("stop", episode_id), stop)

    def inspect_checkpoint(self, episode_id, point_id):
        self._episode(episode_id)
        if point_id not in self.targets:
            raise ValueError("UNKNOWN_TARGET")
        verified = (any(a["point_id"] == point_id and a["goal_verified"] for a in self.actions.values())
                    and distance(self.state, self.targets[point_id]) <= self.config.position_tolerance
                    and self.state.speed_mps <= self.config.stop_speed)
        return {"point_id": point_id, "result": "unknown" if not self._fresh() else "verified" if verified else "not_verified"}

    def finish_task(self, episode_id, task_id):
        self._episode(episode_id)
        tasks = {"visit_A": ["A"], "visit_B": ["B"], "visit_all": list(self.targets)}
        if task_id not in tasks:
            raise ValueError("INVALID_ARGUMENT: unknown task")
        checks = [{"point_id": point, "result": "verified" if self._fresh() and any(
            a["point_id"] == point and a["goal_verified"] for a in self.actions.values()) else "not_verified"}
            for point in tasks[task_id]]
        verified = bool(checks) and all(check["result"] == "verified" for check in checks)
        return {"task_id": task_id, "verified": verified and not self.active and self.state.speed_mps <= self.config.stop_speed,
                "checks": checks}

    def request_replan(self, request_id, episode_id, action_id, pump=None):
        """Synchronous local transport; pump must advance real observations on ROS.

        An external backend must supply its observation pump, never fall back
        to the mathematical plant. Old action stops before new action exists.
        """
        # 兼容旧接口名称：停止旧动作后重新提交原参考路径，不在本层重新规划。
        # 上层需要更换路线时，应取消并等待停稳，再通过 follow_path 提交新参考。
        self._episode(episode_id)
        if self.backend != "development_plant" and pump is None:
            raise ValueError("INVALID_ARGUMENT: external observation pump required")
        def replan():
            self.get_action(episode_id, action_id)
            if self.active and self.active != action_id:
                raise ValueError("BUSY")
            point = self.actions[action_id]["point_id"]
            if self.actions[action_id]["state"] not in TERMINAL:
                self.actions[action_id]["pending"] = ("cancelled", "REPLAN_REQUESTED")
                deadline = time.monotonic() + 10
                while self.active:
                    if time.monotonic() > deadline:
                        raise ValueError("INTERRUPTED: stop unverified")
                    (pump or self.step)()
            return self.follow_path(f"replan-{uuid.uuid4().hex}", episode_id, point, self.actions[action_id]["path"],
                                    desired_speed_mps=self.actions[action_id].get('desired_speed_mps'))
        return self._request(request_id, ("replan", episode_id, action_id), replan)

    def inject_fault(self, fault):
        """Experiment harness only; deliberately excluded from contract facade."""
        if fault not in (None, "blocked", "no_progress", "invalid_observation", "solver_failed"):
            raise ValueError("INVALID_ARGUMENT")
        self._fault = fault
        self.valid = fault != "invalid_observation"

    def _event(self, kind, action_id):
        evidence_id = f"event-{len(self.events)}"
        self.events.append({"evidence_id": evidence_id, "run_id": self.run_id,
            "episode_id": self.episode_id, "action_id": action_id, "type": kind, "sim_time_s": self.sim_time,
            "observation_id": f"obs-{self._sequence}", "source_refs": [self.backend],
            "validity": "valid" if self._fresh() else "invalid"})
        self.actions[action_id]["evidence_refs"].append(evidence_id)

    def step(self, measured_state=None, measured_time=None):
        # 单周期主入口：接入观测 → 执行监督 → 请求控制 → 更新停稳判定。
        # external=True 时只使用实测状态；只有便携开发模式才调用 advance 模拟运动。
        external = measured_state is not None
        if external:
            if measured_time is None or not math.isfinite(measured_time) or measured_time < self.sim_time:
                raise ValueError("INVALID_ARGUMENT: nonmonotonic simulation clock")
            if any(not math.isfinite(v) for v in asdict(measured_state).values()):
                raise ValueError("STALE_OBSERVATION")
            self.state = measured_state
            self.sim_time = measured_time
        self.received_monotonic_s = time.monotonic()
        cfg = self.config
        # 默认请求制动；仅当活动动作没有待处理结束原因时，才允许控制器给出运动量。
        accel, steer, diagnostic = -cfg.max_accel, 0.0, {"solver_status": "stopping"}
        action = self.actions.get(self.active)
        if action:
            if action["state"] == "accepted":
                self._event("running", self.active)
            action["state"] = "running"
            interlock_reason = self.motion_interlock() if self.motion_interlock is not None else None
            if interlock_reason:
                action["pending"] = action["pending"] or ("cancelled", interlock_reason)
            gap = distance(self.state, action["path"][-1])
            if not self.valid:
                action["pending"] = ("failed", "STALE_OBSERVATION")
            elif self._fault == "solver_failed":
                action["pending"] = ("failed", "SOLVER_FAILED")
            elif self.sim_time - action["started"] >= cfg.timeout:
                action["pending"] = action["pending"] or ("timed_out", "EXECUTION_TIMEOUT")
            if self.progress_mode=='route_arc':
                station=project_path(self.state.x_m,self.state.y_m,action['path'])[0]
                if station>action['best_station_m']+.02:
                    action['best_station_m'],action['last_progress']=station,self.sim_time
            elif gap < action["best_distance"] - 0.02:
                action["best_distance"], action["last_progress"] = gap, self.sim_time
            if self.sim_time - action["last_progress"] >= cfg.no_progress:
                action["pending"] = action["pending"] or ("failed", "NO_PROGRESS")
            if not action["pending"]:
                # ROS 模式这里同步调用 MpcClient，由它处理跨进程通信与等待时限。
                try:
                    speed_options = {} if action.get('desired_speed_mps') is None else {'desired_speed_mps':action['desired_speed_mps']}
                    accel, steer, diagnostic = validate_control(*self.controller(self.state, action["path"], self.steer, cfg, **speed_options), cfg)
                except (ValueError, RuntimeError) as error:
                    action["pending"] = ("failed", "SOLVER_FAILED")
                    diagnostic = {"solver_status": "failed", "controller_error": str(error)}
                    diagnostic.update(getattr(error, 'diagnostic', {}))
                action['goal_braking'] = gap <= self.goal_brake_radius_m or (action['goal_braking'] and gap <= cfg.position_tolerance)
                if action['goal_braking']:
                    diagnostic['supervisory_brake_override'] = True
                    accel = -cfg.max_accel
                else:
                    diagnostic['supervisory_brake_override'] = False
        # A wall-clock lease may expire while control is computing. Recheck
        # before applying its result to the owned plant; never revive old motion.
        if action and self.motion_interlock is not None:
            interlock_reason = self.motion_interlock()
            if interlock_reason:
                action["pending"] = action["pending"] or ("cancelled", interlock_reason)
                accel, steer = -cfg.max_accel, 0.0
                diagnostic['motion_interlock'] = interlock_reason
        # 再次约束实际输出的转角变化率，避免控制切换导致转角突变。
        self.steer = max(self.steer - cfg.steer_rate*cfg.dt, min(self.steer + cfg.steer_rate*cfg.dt, steer))
        if not external:
            self.state = advance(self.state, accel, self.steer, cfg)
        if not external and self._fault in ("blocked", "no_progress"):
            self.state.speed_mps = 0.0
            if hasattr(self, "_previous_state"):
                self.state = State(**self._previous_state)
                self.state.speed_mps = 0.0
        self._previous_state = asdict(self.state)
        if not external:
            self.sim_time += cfg.dt
        self._sequence += 1
        if action:
            gap = distance(self.state, action["path"][-1])
            action["sim_time_s"] = self.sim_time
            action["progress"] = max(action["progress"], min(1.0, 1-gap/max(action["initial_distance"], 0.01)))
            if self.progress_mode=='route_arc':
                length=sum(math.dist(a,b) for a,b in zip(action['path'],action['path'][1:]))
                action['progress']=min(1.,action['best_station_m']/max(.01,length))
            # 成功需要到点且低速持续 dwell；失败/取消同样需要有效观测证明停稳。
            # 当前成功条件不包含最终朝向；观测无效时不能累计停稳证据。
            settled = self.valid and self.state.speed_mps <= cfg.stop_speed and (action["pending"] or gap <= cfg.position_tolerance)
            if settled:
                if action["settled_since"] is None:
                    action["settled_since"] = self.sim_time
                if self.sim_time-action["settled_since"] >= cfg.dwell:
                    terminal, reason = action["pending"] or ("succeeded", "GOAL_VERIFIED")
                    action.update(state=terminal, reason_code=reason, goal_verified=terminal == "succeeded")
                    self._event(terminal, self.active)
                    self.active = None
            else:
                action["settled_since"] = None
        if action:
            diagnostic["position_error_m"] = distance(self.state, action["path"][-1])
            diagnostic['nearest_point_distance_m'] = min(distance(self.state, point) for point in action['path'])
            diagnostic.update(tracking_error(self.state, action['path']))
        diagnostic['applied_acceleration_mps2'] = accel
        return {"observation": self.observe(self.episode_id), "control": {"acceleration_mps2": accel, "steer_rad": self.steer}, "diagnostic": diagnostic}

    def reset(self):
        if self.active or self.state.speed_mps > self.config.stop_speed:
            raise ValueError("BUSY: stop before reset")
        self.episode_id = uuid.uuid4().hex
        self.actions.clear()
        self.requests.clear()
        self.state = State()
        self.initial_state = asdict(self.state)
        self.sim_time = 0.0
        self.steer = 0.0
        self.inject_fault(None)
        self._sequence = 0
        self.received_monotonic_s = time.monotonic()
        if hasattr(self, "_previous_state"):
            del self._previous_state

    def save(self, directory, trajectory):
        destination = Path(directory) / self.run_id
        destination.mkdir(parents=True, exist_ok=False)
        digest = hashlib.sha256()
        package = Path(__file__).resolve().parents[1]
        for source in sorted(package.rglob("*.py")):
            digest.update(source.relative_to(package).as_posix().encode())
            digest.update(source.read_bytes())
        manifest = {"software_version": "0.1.0", "source_sha256": digest.hexdigest(),
                    "python": platform.python_version(), "platform": platform.platform(),
                    "run_id": self.run_id, "episode_id": self.episode_id, "seed": 0,
                    "initial_state": self.initial_state,
                    "action_plan": [a["point_id"] for a in self.actions.values()],
                    "config": asdict(self.config), "targets": self.targets, "backend": self.backend,
                    "reference_paths": [a["path"] for a in self.actions.values()], "routes": self.routes,
                    "reference_desired_speeds_mps":[a.get('desired_speed_mps') for a in self.actions.values()],
                    "route_speeds_mps":self.route_speeds,
                    "controller_backend": self.controller_name, "controller_settings": self.controller_settings}
        (destination / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        for name, rows in (("trajectory", trajectory), ("events", self.events)):
            (destination / f"{name}.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows), encoding="utf-8")
        return destination
