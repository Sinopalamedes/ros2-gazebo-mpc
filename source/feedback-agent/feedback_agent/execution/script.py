"""In-process semantic implementation of execution contract 0.1.

No physics claim: positions and stop verification are scripted observations.
Fault configuration stays private and is never included in observations.
"""
from copy import deepcopy
import time
from uuid import uuid4
from ..domain.tasks import POINTS
from ..domain.actions import validate_decision


class ScriptEnvironment:
    def __init__(self, scenario="normal"):
        if scenario not in ("normal", "recoverable", "unrecoverable", "stale"):
            raise ValueError("UNKNOWN_SCENARIO")
        self._scenario = scenario
        self.run_id = str(uuid4())
        self.reset()

    def reset(self):
        self.episode_id = str(uuid4())
        self.actions = {}
        self.requests = {}
        self.verified = set()
        self.position = None
        self.speed = 0.0
        self.sim_time = 0.0
        self._observation_index = 0
        self._replanned = False
        self.task = None

    def bind_task(self, task):
        if not task.points or any(p not in POINTS for p in task.points):
            raise ValueError("INVALID_TASK")
        self.task = task

    def _episode(self, episode_id):
        if episode_id != self.episode_id:
            raise ValueError("STALE_EPISODE")

    def _once(self, request_id, payload, operation):
        if not isinstance(request_id, str) or not request_id:
            raise ValueError("INVALID_ARGUMENT")
        if request_id in self.requests:
            old_payload, result = self.requests[request_id]
            if payload != old_payload:
                raise ValueError("REQUEST_CONFLICT")
            return deepcopy(result)
        result = operation()
        self.requests[request_id] = (deepcopy(payload), deepcopy(result))
        return deepcopy(result)

    def observe(self, episode_id):
        self._episode(episode_id)
        self._observation_index += 1
        return dict(run_id=self.run_id, episode_id=self.episode_id, contract_version="0.1",
                    observation_id=f"obs-{self._observation_index}", sim_time_s=self.sim_time,
                    received_monotonic_s=time.monotonic(), frame_id="script-map-rear-axle",
                    vehicle_state=dict(x_m=float(POINTS.index(self.position) + 1) if self.position else 0.0,
                                       y_m=0.0, yaw_rad=0.0, speed_mps=self.speed),
                    validity="stale" if self._scenario == "stale" else "valid",
                    source_refs=["script-observer"])

    def _active(self):
        return [a for a in self.actions.values() if a["state"] in ("accepted", "running")]

    def navigate_to(self, request_id, episode_id, point_id):
        self._episode(episode_id)
        if point_id not in POINTS:
            raise ValueError("UNKNOWN_TARGET")
        def create():
            if self.observe(episode_id)["validity"] != "valid":
                raise ValueError("STALE_OBSERVATION")
            if self._active():
                raise ValueError("BUSY")
            action_id = str(uuid4())
            action = dict(action_id=action_id, point_id=point_id, state="accepted",
                          reason_code=None, progress=0.0, evidence_refs=[],
                          sim_time_s=self.sim_time, goal_verified=False)
            self.actions[action_id] = action
            return action
        return self._once(request_id, ("navigate_to", point_id), create)

    def get_action(self, episode_id, action_id):
        self._episode(episode_id)
        if action_id not in self.actions:
            raise ValueError("UNKNOWN_ACTION")
        action = self.actions[action_id]
        if action["state"] == "accepted":
            action["state"] = "running"
            self.speed = 0.5
        elif action["state"] == "running":
            self.sim_time += 1.0
            blocked = self._scenario in ("recoverable", "unrecoverable") and not self._replanned
            blocked = blocked or self._scenario == "unrecoverable"
            action.update(state="failed" if blocked else "succeeded",
                          goal_verified=not blocked,
                          reason_code="NO_PROGRESS" if blocked else None,
                          progress=0.0 if blocked else 1.0, sim_time_s=self.sim_time,
                          evidence_refs=[f"execution-{action_id}"])
            self.speed = 0.0
            if not blocked:
                self.position = action["point_id"]
        return deepcopy(action)

    def inspect_checkpoint(self, episode_id, point_id):
        self._episode(episode_id)
        if point_id not in POINTS:
            raise ValueError("UNKNOWN_TARGET")
        valid = self.observe(episode_id)["validity"] == "valid"
        arrived = valid and self.position == point_id and self.speed == 0
        if arrived:
            self.verified.add(point_id)
        failed = any(a["state"] == "failed" and a["point_id"] == point_id for a in self.actions.values())
        return dict(inspection="verified" if arrived else "blocked" if valid and failed else "unknown",
                    point_id=point_id, goal_verified=arrived,
                    evidence_refs=[f"checkpoint-{point_id}-{self._observation_index}"])

    def cancel_action(self, request_id, episode_id, action_id):
        self._episode(episode_id)
        def cancel():
            if action_id not in self.actions:
                raise ValueError("UNKNOWN_ACTION")
            action = self.actions[action_id]
            if action["state"] in ("accepted", "running"):
                action.update(state="cancelled", reason_code="INTERRUPTED")
                self.speed = 0.0
            return dict(cancel_requested=True, action_id=action_id)
        return self._once(request_id, ("cancel_action", action_id), cancel)

    def request_replan(self, request_id, episode_id, action_id):
        self._episode(episode_id)
        def replan():
            if action_id not in self.actions:
                raise ValueError("UNKNOWN_ACTION")
            old = self.actions[action_id]
            if old["state"] in ("cancelled", "succeeded", "timed_out"):
                raise ValueError("INVALID_STATE")
            self.stop_vehicle(request_id + "-stop", episode_id)
            self._replanned = True
            return self.navigate_to(request_id + "-new", episode_id, old["point_id"])
        return self._once(request_id, ("request_replan", action_id), replan)

    def stop_vehicle(self, request_id, episode_id):
        self._episode(episode_id)
        def stop():
            for action in self._active():
                action.update(state="cancelled", reason_code="INTERRUPTED")
            self.speed = 0.0
            return dict(stop_requested=True, stop_verified=self.observe(episode_id)["validity"] == "valid")
        return self._once(request_id, ("stop_vehicle",), stop)

    def finish_task(self, episode_id, task_id):
        self._episode(episode_id)
        verified = bool(self.task and self.task.task_id == task_id
                        and set(self.task.points) <= self.verified and not self._active() and self.speed == 0)
        return dict(goal_verified=verified)

    def execute(self, tool, arguments, request_id):
        validate_decision(dict(tool=tool, arguments=arguments))
        method = getattr(self, tool)
        args = dict(arguments, episode_id=self.episode_id)
        if tool in ("navigate_to", "cancel_action", "request_replan", "stop_vehicle"):
            args["request_id"] = request_id
        return method(**args)
