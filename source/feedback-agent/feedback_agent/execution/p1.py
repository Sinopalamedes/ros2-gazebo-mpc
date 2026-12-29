"""Normalize P1 contract 0.1 without changing the execution provider.

Task aggregation belongs to P2; P1's fixed visit_A/visit_B/visit_all IDs are
not silently substituted for arbitrary P2 tasks. Raw P1 checks remain evidence.
"""
import copy
import json
import math
import time
import threading
from collections import OrderedDict
from ..domain.actions import validate_decision
from .protocol import ExecutionError, TERMINAL


class P1Adapter:
    def __init__(self, transport, references=None, *, identity=None,
                 stop_timeout_s=3.0, poll_interval_s=0.05, stop_speed=0.05, stop_dwell_s=0.5,
                 motion_guard=None, cleanup_transport=None, desired_speed_mps=None):
        self.transport = transport
        self.cleanup_transport = cleanup_transport if cleanup_transport is not None else transport
        if desired_speed_mps is not None and (type(desired_speed_mps) not in (int,float)
                or not math.isfinite(desired_speed_mps) or not 0<desired_speed_mps<=100):
            raise ValueError('INVALID_DESIRED_SPEED')
        self.desired_speed_mps=desired_speed_mps
        identity = identity if identity is not None else transport.health()
        if (not isinstance(identity, dict) or identity.get("contract_version") != "0.1"
                or any(not isinstance(identity.get(key), str) or not identity[key] for key in ("run_id", "episode_id"))):
            raise ExecutionError("CONTRACT_MISMATCH")
        for number in (stop_timeout_s, poll_interval_s, stop_speed, stop_dwell_s):
            if type(number) not in (int, float) or not math.isfinite(number) or number <= 0:
                raise ValueError("INVALID_ADAPTER_BUDGET")
        self.run_id, self.episode_id = identity["run_id"], identity["episode_id"]
        self.references = references
        self.stop_timeout_s, self.poll_interval_s = stop_timeout_s, poll_interval_s
        self.stop_speed, self.stop_dwell_s = stop_speed, stop_dwell_s
        self.task = None
        self._actions = {}
        self._verified = set()
        self._requests = {}
        self.motion_guard = motion_guard
        self._samples = OrderedDict()
        self._observation_lock = threading.Lock()
        self._last_sim_time = None
        self._observation_fault = None

    def _episode(self, episode_id):
        if episode_id != self.episode_id:
            raise ExecutionError("STALE_EPISODE")

    def bind_task(self, task):
        if self.task is not None:
            raise ExecutionError("ADAPTER_ALREADY_BOUND")
        self.task = task

    def _call(self, tool, arguments, *, transport=None):
        try:
            client = self.transport if transport is None else transport
            result = client(tool, dict(arguments, episode_id=self.episode_id))
        except ExecutionError:
            raise
        except Exception:
            raise ExecutionError("P1_CALL_FAILED") from None
        if not isinstance(result, dict):
            raise ExecutionError("INVALID_RESPONSE")
        return result

    def observe(self, episode_id, *, transport=None):
        self._episode(episode_id)
        if self._observation_fault is not None:
            raise ExecutionError(self._observation_fault)
        value = self._call("observe", {}, transport=transport)
        if value.get("run_id") != self.run_id or value.get("episode_id") != self.episode_id:
            raise ExecutionError("STALE_EPISODE")
        if value.get("contract_version") != "0.1" or value.get("frame_id") != "world":
            raise ExecutionError("CONTRACT_MISMATCH")
        try:
            state = {k: value["vehicle_state"][k] for k in ("x_m", "y_m", "yaw_rad", "speed_mps")}
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in state.values()):
                raise ValueError()
            if (state["speed_mps"] < 0 or not isinstance(value["observation_id"], str)
                    or not 1 <= len(value["observation_id"]) <= 128):
                raise ValueError()
            if (type(value["sim_time_s"]) not in (int, float) or not math.isfinite(value["sim_time_s"])
                    or value["sim_time_s"] < 0):
                raise ValueError()
        except (KeyError, TypeError, ValueError):
            raise ExecutionError("INVALID_OBSERVATION") from None
        # Duplicate reads must not renew a frozen sample's local freshness.
        with self._observation_lock:
            sample_id = value["observation_id"]
            signature = (value["sim_time_s"], state)
            if sample_id in self._samples:
                previous, received = self._samples[sample_id]
                if previous != signature:
                    self._observation_fault = "OBSERVATION_CONFLICT"
                    raise ExecutionError("OBSERVATION_CONFLICT")
            else:
                if self._last_sim_time is not None and value["sim_time_s"] <= self._last_sim_time:
                    self._observation_fault = "STALE_OBSERVATION"
                    raise ExecutionError("STALE_OBSERVATION")
                received = time.monotonic()
                self._samples[sample_id] = (copy.deepcopy(signature), received)
                self._last_sim_time = value["sim_time_s"]
                while len(self._samples) > 64:
                    self._samples.popitem(last=False)
            if value["sim_time_s"] < self._last_sim_time:
                self._observation_fault = "STALE_OBSERVATION"
                raise ExecutionError("STALE_OBSERVATION")
        # Remote monotonic clocks (e.g. WSL and Windows) need not share origin.
        return dict(run_id=self.run_id, episode_id=self.episode_id, contract_version="0.1",
                    observation_id=value["observation_id"], sim_time_s=value["sim_time_s"],
                    received_monotonic_s=received, frame_id="world", vehicle_state=state,
                    validity="valid" if value.get("validity") == "valid" else "invalid",
                    source_refs=["p1-observe"])

    def _action(self, action_id, *, transport=None):
        if action_id not in self._actions:
            raise ExecutionError("UNKNOWN_ACTION")
        raw = self._call("get_action", {"action_id": action_id}, transport=transport)
        if raw.get("action_id") != action_id or raw.get("state") not in TERMINAL | {"accepted", "running"}:
            raise ExecutionError("INVALID_ACTION_RESPONSE")
        action = {key: raw.get(key) for key in ("action_id", "state", "reason_code", "progress",
                                               "evidence_refs", "sim_time_s", "goal_verified")}
        action["point_id"] = self._actions[action_id]["point_id"]
        self._actions[action_id] = copy.deepcopy(action)
        return action

    def _submit(self, tool, args, request_id):
        if tool == "navigate_to":
            if self.references is None:
                raise ExecutionError("REFERENCE_REQUIRED")
            observation = self.observe(self.episode_id)
            try:
                points = self.references.reference(args["point_id"], observation)
            except ValueError as error:
                raise ExecutionError(str(error)) from None
            if self.motion_guard is not None:
                self.motion_guard()
            payload=dict(args,points=points,frame_id="world",request_id=request_id)
            if self.desired_speed_mps is not None:payload['desired_speed_mps']=self.desired_speed_mps
            raw = self._call("follow_path",payload)
        else:
            if self.motion_guard is not None:
                self.motion_guard()
            raw = self._call(tool, dict(args, request_id=request_id))
            self._action(args["action_id"])
        if not isinstance(raw.get("action_id"), str) or raw.get("state") not in {"accepted", "running"}:
            raise ExecutionError("INVALID_ACTION_RESPONSE")
        point_id = args.get("point_id") or self._actions[args["action_id"]]["point_id"]
        action = dict(action_id=raw["action_id"], point_id=point_id, state=raw["state"], goal_verified=False)
        self._actions[action["action_id"]] = action
        return action

    def execute(self, tool, arguments, request_id=None):
        if self.task is None:
            validate_decision({"tool": tool, "arguments": arguments})
        else:
            validate_decision({"tool": tool, "arguments": arguments}, allowed_points=self.task.points)
        if tool in {"navigate_to", "request_replan", "cancel_action", "stop_vehicle"}:
            if not isinstance(request_id, str) or not request_id:
                raise ExecutionError("INVALID_ARGUMENT")
        signature = json.dumps([tool, arguments], sort_keys=True)
        if request_id in self._requests:
            previous, result = self._requests[request_id]
            if previous != signature:
                raise ExecutionError("REQUEST_CONFLICT")
            return copy.deepcopy(result)
        if tool in ("navigate_to", "request_replan"):
            if not isinstance(request_id, str) or not request_id:
                raise ExecutionError("INVALID_ARGUMENT")
            if tool == "request_replan" and arguments["action_id"] not in self._actions:
                raise ExecutionError("UNKNOWN_ACTION")
            result = self._submit(tool, arguments, request_id)
        elif tool == "observe":
            result = self.observe(self.episode_id)
        elif tool == "get_action":
            time.sleep(self.poll_interval_s)
            result = self._action(arguments["action_id"])
        elif tool == "inspect_checkpoint":
            raw = self._call(tool, arguments)
            point = arguments["point_id"]
            candidates = [a for a in self._actions.values() if a["point_id"] == point]
            succeeded = any(a.get("state") == "succeeded" and a.get("goal_verified") is True for a in candidates)
            verified = succeeded and raw.get("point_id") == point and raw.get("result") == "verified"
            if verified:
                self._verified.add(point)
            result = dict(point_id=point, inspection="verified" if verified else "unknown",
                          goal_verified=verified, evidence_refs=[a["action_id"] for a in candidates],
                          provider_result=raw.get("result"))
        elif tool == "finish_task":
            observed = self.observe(self.episode_id)
            complete = bool(self.task and arguments["task_id"] == self.task.task_id
                            and set(self.task.points) <= self._verified
                            and all(a["state"] in TERMINAL for a in self._actions.values())
                            and observed["validity"] == "valid" and observed["vehicle_state"]["speed_mps"] <= self.stop_speed)
            result = dict(goal_verified=complete, verification_owner="P2", checks=sorted(self._verified))
        elif tool == "stop_vehicle":
            result = self.stop_vehicle(request_id, self.episode_id)
        else:
            # Cancellation acknowledges a request; callers still query terminal state.
            result = self._call(tool, dict(arguments, request_id=request_id))
        if tool in {"navigate_to", "request_replan", "cancel_action", "stop_vehicle"}:
            self._requests[request_id] = (signature, copy.deepcopy(result))
        return result

    def stop_vehicle(self, request_id, episode_id):
        self._episode(episode_id)
        self._call("stop_vehicle", {"request_id": request_id}, transport=self.cleanup_transport)
        deadline = time.monotonic() + self.stop_timeout_s
        settled_since = None
        while time.monotonic() < deadline:
            try:
                observation = self.cleanup_observe(episode_id)
                statuses = [self._action(action_id,transport=self.cleanup_transport) for action_id in list(self._actions)]
            except ExecutionError:
                return dict(stop_requested=True, stop_verified=False)
            quiet = (observation["validity"] == "valid"
                     and observation["vehicle_state"]["speed_mps"] <= self.stop_speed)
            stamp = observation["sim_time_s"]
            if quiet:
                settled_since = stamp if settled_since is None else settled_since
                # Accumulate physical stop evidence while the provider settles
                # its action. Both conditions must hold before returning.
                if stamp - settled_since >= self.stop_dwell_s and all(a["state"] in TERMINAL for a in statuses):
                    return dict(stop_requested=True, stop_verified=True)
            else:
                settled_since = None
            time.sleep(self.poll_interval_s)
        return dict(stop_requested=True, stop_verified=False)

    def cleanup_observe(self, episode_id):
        return self.observe(episode_id,transport=self.cleanup_transport)
