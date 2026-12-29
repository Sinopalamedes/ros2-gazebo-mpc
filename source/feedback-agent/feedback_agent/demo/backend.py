"""Owned demonstration backends, never connections to an existing simulator.

The optional P1 host imports the sibling development plant and exposes its
actual HTTP facade. Only this harness selects controlled faults; P2 observes
ordinary public feedback. No ROS module or running instance is used.
"""
from collections import deque
from copy import deepcopy
from dataclasses import asdict
import hashlib
import importlib
import math
from pathlib import Path
import sys
import threading
import time

from ..execution.p1 import P1Adapter
from ..execution.script import ScriptEnvironment
from ..execution.profile import freeze_math_profile, verify_math_profile
from ..execution.process_transport import ProcessTransport
from ..execution.session import SessionClient
from ..planning.reference import validate_reference
from ..state import ObservationMonitor


P1_SOURCE = Path(__file__).resolve().parents[3] / "vehicle-execution" / "src"
SCENARIOS = ("normal", "recoverable", "unrecoverable", "stale")
TARGETS = {"A": [2.0, 0.0], "B": [4.0, 0.0], "C": [6.0, 0.0]}
_LOADED_SOURCE_HASHES = None
_MATH_MODULES = {"vehicle_execution", "vehicle_execution.control_contract", "vehicle_execution.control",
                 "vehicle_execution.control.model", "vehicle_execution.control.mpc", "vehicle_execution.control.metrics",
                 "vehicle_execution.execution", "vehicle_execution.execution.engine", "vehicle_execution.execution.api",
                 "vehicle_execution.execution.deployment", "vehicle_execution.execution.guarded"}


def _source_fingerprints():
    return {name: hashlib.sha256(Path(sys.modules[name].__file__).read_bytes()).hexdigest()
            for name in sorted(_MATH_MODULES) if name in sys.modules}


def p1_available():
    return (P1_SOURCE / "vehicle_execution/execution/engine.py").is_file()


class LaneReferences:
    """Only the known empty straight demo lane, not a general path planner."""
    def reference(self, point_id, observation):
        if point_id not in TARGETS:
            raise ValueError("UNKNOWN_TARGET")
        state = observation["vehicle_state"]
        if observation.get("validity") != "valid" or observation.get("frame_id") != "world":
            raise ValueError("STALE_OBSERVATION")
        x, y, yaw = (state[k] for k in ("x_m", "y_m", "yaw_rad"))
        end = TARGETS[point_id][0]
        if (not all(type(n) in (int, float) and math.isfinite(n) for n in (x, y, yaw))
                or abs(y) > .01 or abs(yaw) > .01 or end - x <= .01):
            raise ValueError("REFERENCE_START_MISMATCH")
        count = max(1, math.ceil((end - x) / .1))
        return validate_reference([[x + (end-x)*i/count, 0.0] for i in range(count+1)])


class P1Host:
    label = "P1 数学执行端 · 实际 HTTP 接口"

    def __init__(self, scenario="normal", speedup=2.0, *, targets=None, references=None, protected=False, lease_s=5.):
        global _LOADED_SOURCE_HASHES
        if scenario not in SCENARIOS:
            raise ValueError("UNKNOWN_SCENARIO")
        if type(speedup) not in (int, float) or not math.isfinite(speedup) or not .5 <= speedup <= 10:
            raise ValueError("INVALID_DEMO_SPEED")
        if not p1_available():
            raise ValueError("P1_SOURCE_REQUIRED")
        source = str(P1_SOURCE)
        if source not in sys.path:
            sys.path.insert(0, source)
        Execution = importlib.import_module("vehicle_execution.execution").Execution
        api = importlib.import_module("vehicle_execution.execution.api")
        guarded = importlib.import_module("vehicle_execution.execution.guarded")
        fingerprints = _source_fingerprints()
        if _LOADED_SOURCE_HASHES is not None and fingerprints != _LOADED_SOURCE_HASHES:
            raise ValueError("P1_SOURCE_CHANGED_RESTART_DEMO")
        _LOADED_SOURCE_HASHES = dict(fingerprints)
        selected_targets = TARGETS if targets is None else targets
        self.engine = Execution(targets=deepcopy(selected_targets))
        self.speedup = speedup
        self.targets = deepcopy(selected_targets)
        self._stop = threading.Event()
        self._closed = False
        self.monitor = None
        self.session_client = None
        self._transports = []
        self._trajectory = deque(maxlen=1200)
        self._observations = deque(maxlen=6000)
        self._control = {"acceleration_mps2": 0.0, "steer_rad": 0.0}
        self._failure = None
        self._source_hashes = dict(fingerprints)
        self._execution_profile = freeze_math_profile(self.engine.run_id,self.engine.episode_id,
                                                       asdict(self.engine.config),self.engine.targets,fingerprints)

        class DemoFacade(guarded.GuardedFacade if protected else api.Facade):
            reference = []

            def call(facade, method, arguments):
                if method == "request_replan" and scenario == "recoverable":
                    # Harness-owned condition changes; never a P2/model tool.
                    with facade.condition:
                        facade.engine.inject_fault(None)
                result = super().call(method, arguments)
                if method in {"follow_path", "request_replan", "submit_path"} and "action_id" in result:
                    with facade.condition:
                        facade.reference = deepcopy(facade.engine.actions[result["action_id"]]["path"])
                return result

        self.facade = DemoFacade(self.engine,model_path=P1_SOURCE.parent/'description/vehicle.urdf') if protected else DemoFacade(self.engine)
        if scenario in {"recoverable", "unrecoverable"}:
            self.engine.inject_fault("no_progress")
        elif scenario == "stale":
            self.engine.valid = False
        self.server = api.start_server(self.facade, 0)
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self._thread = threading.Thread(target=self._advance, daemon=True, name="demo-owned-p1")
        self._thread.start()
        try:
            execution_client=ProcessTransport(self.url,timeout_s=2.0)
            cleanup_client=ProcessTransport(self.url,timeout_s=2.0)
            reader_client=ProcessTransport(self.url,timeout_s=2.0)
            self._transports=[execution_client,cleanup_client,reader_client]
            if protected:
                renewal_client=ProcessTransport(self.url,timeout_s=2.0)
                reconcile_client=ProcessTransport(self.url,timeout_s=2.0)
                self._transports.extend([renewal_client,reconcile_client])
                self.session_client=SessionClient(execution_client,reconcile_client,renewal_client,cleanup_client,lease_s=lease_s)
                self._execution_profile=freeze_math_profile(self.engine.run_id,self.engine.episode_id,
                    asdict(self.engine.config),self.engine.targets,fingerprints,protected_profile=self.session_client.profile)
            self.environment = P1Adapter(self.session_client if protected else execution_client, LaneReferences() if references is None else references,
                                         stop_timeout_s=2.0, poll_interval_s=.03,
                                         stop_speed=self.engine.config.stop_speed,
                                         stop_dwell_s=self.engine.config.dwell,
                                         motion_guard=self._verify_profile,
                                         cleanup_transport=self.session_client.cleanup_call if protected else cleanup_client)
            # A separate read-only client avoids sharing transport state with motion I/O.
            reader = P1Adapter(reader_client, identity=dict(
                contract_version="0.1", run_id=self.engine.run_id, episode_id=self.engine.episode_id))
            self.monitor = ObservationMonitor(lambda: reader.observe(reader.episode_id),
                                              reader.run_id, reader.episode_id)
            self.monitor.start()
            self.monitor.wait_initial(2.2)
        except Exception:
            self.close()
            raise

    def _advance(self):
        interval = self.engine.config.dt / self.speedup
        while not self._stop.is_set():
            began = time.monotonic()
            try:
                row = self.facade.tick()
                with self.facade.condition:
                    self._control = row["control"]
                    state = row["observation"]["vehicle_state"]
                    self._trajectory.append([state["x_m"], state["y_m"]])
                    self._observations.append(deepcopy(row["observation"]))
            except Exception:
                self._failure = "SIMULATION_ERROR"
                return
            self._stop.wait(max(.001, interval-(time.monotonic()-began)))

    def snapshot(self):
        with self.facade.condition:
            engine = self.engine
            action = engine.actions.get(engine.active)
            if action is None and engine.actions:
                action = list(engine.actions.values())[-1]
            public_action = None if action is None else {
                k: deepcopy(action.get(k)) for k in
                ("action_id", "point_id", "state", "reason_code", "progress", "goal_verified")}
            return dict(observation=engine.observe(engine.episode_id), action=public_action,
                        reference=deepcopy(self.facade.reference), trajectory=list(self._trajectory),
                        observations=list(self._observations),
                        targets=deepcopy(self.targets), control=dict(self._control),
                        backend="p1-mathematical", backend_label=self.label,
                        speedup=self.speedup, failure=self._failure)

    def profile(self):
        return dict(backend="p1-mathematical", source_hashes=dict(self._source_hashes),
                    deployment_profile=deepcopy(self.session_client.profile) if self.session_client else None,
                    speedup=self.speedup, run_id=self.engine.run_id, episode_id=self.engine.episode_id,
                    contract_version="0.1", targets=deepcopy(self.targets),
                    observation_mode="independent-read-only-worker", state_schema="p2-state-0.1",
                    io_mode="five-spawned-http-workers" if self.session_client else "three-spawned-http-workers", http_deadline_s=2.0,
                    execution_profile=deepcopy(self._execution_profile),
                    note="Owned development plant; default P1 control configuration; no ROS")

    def _verify_profile(self):
        with self.facade.condition:
            verify_math_profile(self._execution_profile,self.engine.run_id,self.engine.episode_id,
                                asdict(self.engine.config),self.engine.targets,_source_fingerprints(),
                                protected_profile=self.session_client.profile if self.session_client else None)

    def state_snapshot(self):
        return self.monitor.snapshot()

    def io_snapshot(self):
        return [client.snapshot() for client in self._transports]

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self.monitor is not None:
            self.monitor.close()
        if self.session_client is not None:
            try:self.session_client.close()
            except Exception:pass
        for client in self._transports:
            client.close()
        # Reject late requests before tearing down this owned mathematical plant.
        self.facade.close()
        self._stop.set()
        self._thread.join(timeout=2)
        self.server.shutdown()
        self.server.server_close()


class ScriptHost:
    label = "脚本替身 · 无物理仿真"

    def __init__(self, scenario="normal", speedup=2.0):
        class PacedScript(ScriptEnvironment):
            def get_action(self, *args, **kwargs):
                time.sleep(.3)
                return super().get_action(*args, **kwargs)
        self.environment = PacedScript(scenario)

    def snapshot(self):
        env = self.environment
        actions = list(env.actions.values())
        return dict(observation=env.observe(env.episode_id), action=deepcopy(actions[-1]) if actions else None,
                    reference=[], trajectory=[], targets={p: [i+1, 0] for i, p in enumerate(("A", "B", "C"))},
                    control=None, backend="script", backend_label=self.label, speedup=None, failure=None)

    def profile(self):
        return dict(backend="script", run_id=self.environment.run_id, episode_id=self.environment.episode_id,
                    note="Scripted states, no vehicle physics")

    def close(self):
        pass


def make_host(backend, scenario, speedup):
    if backend == "p1":
        return P1Host(scenario, speedup)
    if backend == "script":
        return ScriptHost(scenario)
    raise ValueError("UNKNOWN_DEMO_BACKEND")
