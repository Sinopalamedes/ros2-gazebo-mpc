"""One owned demo mission at a time, with persisted live traces."""
from collections import deque
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

from ..decision.baseline import run_baseline, SupervisorConfig
from ..domain.budget import Budget
from ..domain.tasks import parse_task
from .backend import SCENARIOS, make_host, p1_available, P1Host, P1_SOURCE
from .joint import scenario as planning_map, geometry_from_urdf
from .navigation import PlannedReferences


class DemoError(ValueError):
    pass


class LiveJournal:
    def __init__(self, stream, publish):
        self.stream, self.publish = stream, publish

    def write(self, text):
        self.stream.write(text)
        self.stream.flush()
        self.publish(json.loads(text))

    def flush(self):
        self.stream.flush()


class DemoController:
    def __init__(self, run_dir, *, backend="p1", speedup=2.0, max_run_seconds=120.0):
        if backend not in {"p1", "script"}:
            raise DemoError("UNKNOWN_DEMO_BACKEND")
        self.run_dir = Path(run_dir).resolve()
        self.backend, self.speedup = backend, speedup
        self.max_run_seconds = max_run_seconds
        self._lock = threading.RLock()
        self._thread = None
        self._host = None
        self._cancel = threading.Event()
        self._closed = False
        self._started = 0.0
        self._events = deque(maxlen=160)
        self._files = {}
        self._state = dict(status="idle", run_id=None, task=None, scenario="normal", points=[],
                           phase="IDLE", point_id=None, verified=[], calls=0, recoveries=0,
                           stop_verified=None, result=None, world=None, wall_elapsed_s=0.0)

    def start(self, task_text, scenario):
        if not isinstance(task_text, str) or not isinstance(scenario, str) or scenario not in SCENARIOS:
            raise DemoError("INVALID_DEMO_REQUEST")
        try:
            task = parse_task(task_text)
        except ValueError:
            raise DemoError("INVALID_TASK") from None
        if tuple(sorted(task.points)) != task.points:
            raise DemoError("DEMO_FORWARD_ORDER_REQUIRED")
        with self._lock:
            if self._closed:
                raise DemoError("DEMO_CLOSED")
            if self._thread is not None and self._thread.is_alive():
                raise DemoError("DEMO_BUSY")
            if self.backend == "p1" and not p1_available():
                raise DemoError("P1_SOURCE_REQUIRED")
            run_id = uuid4().hex
            directory = self.run_dir / run_id
            directory.mkdir(parents=True, exist_ok=False)
            self._files = {"trace": directory/"trace.jsonl", "result": directory/"result.json",
                           "profile": directory/"profile.json"}
            self._cancel = threading.Event()
            self._events.clear()
            self._host = None
            self._started = time.monotonic()
            self._state = dict(status="starting", run_id=run_id, task=task_text, scenario=scenario,
                               points=list(task.points), phase="STARTING", point_id=None, verified=[],
                               calls=0, recoveries=0, stop_verified=None, result=None, world=None,
                               wall_elapsed_s=0.0)
            self._thread = threading.Thread(target=self._run, args=(task, scenario, run_id),
                                            daemon=True, name="demo-mission")
            self._thread.start()
            return run_id

    def _publish(self, event):
        with self._lock:
            kind = event["event"]
            item = {"event": kind, "at_s": round(time.monotonic()-self._started, 2)}
            if kind == "phase":
                self._state.update(phase=event["phase"], point_id=event.get("point_id"))
                item.update(phase=event["phase"], point_id=event.get("point_id"))
                if event["phase"] == "RECOVERING_REFERENCE":
                    self._state["recoveries"] += 1
            elif kind == "step_verified":
                self._state["verified"].append(event["point_id"])
                item["point_id"] = event["point_id"]
            elif kind == "intent":
                item["tool"] = event["tool"]
                if event["tool"] == "navigate_to":
                    self._state["calls"] += 1
            elif kind == "recovery_decision":
                self._state["calls"] += 1
                item["skill"] = event["skill"]
            elif kind == "cleanup":
                self._state["phase"] = "STOPPING"
                self._state["stop_verified"] = event["stop_verified"]
                item["stop_verified"] = event["stop_verified"]
            elif kind in {"passive_decision", "execution_decision"}:
                item.update({k: event[k] for k in ("trigger", "decision", "point_id") if k in event})
            elif kind == "path_plan":
                item.update(point_id=event["point_id"], status=event["plan"]["status"])
            elif kind == "result":
                value = event["result"]
                if value.get("state") not in {"succeeded", "failed", "cancelled", "timed_out"}:
                    return
                item.update(state=value["state"], reason=value.get("reason_code"))
            else:
                return
            self._events.append(item)

    def _run(self, task, scenario, run_id):
        host = None
        result = None
        world = None
        try:
            host = (P1Host(scenario, self.speedup, protected=True) if self.backend == "p1"
                    else make_host(self.backend, scenario, self.speedup))
            with self._lock:
                self._host = host
                self._state["status"] = "running"
            profile = dict(demo_run_id=run_id, scenario=scenario, task_points=list(task.points),
                           **host.profile())
            planner = None
            if self.backend == "p1":
                grid = planning_map("curve")
                vehicle = geometry_from_urdf(P1_SOURCE.parent / "description/vehicle.urdf", host.engine.config)
                deployed = host.session_client.profile['document']['geometry']
                if (any(vehicle[k] != deployed[k] for k in ('front_m', 'rear_m', 'half_width_m'))
                        or hashlib.sha256((P1_SOURCE.parent / 'description/vehicle.urdf').read_bytes()).hexdigest()
                        != deployed['model_sha256']):
                    raise ValueError('PROFILE_MISMATCH')
                planner = PlannedReferences(host.environment, host.targets, grid, vehicle,
                                            cancelled=self._cancel.is_set)
                profile.update(policy_mode="deterministic-passive-stop", planning_mode="per-goal-hybrid-a-star",
                               map=grid, vehicle_geometry=vehicle,
                               recovery_mode="stop-on-failure-no-reference-retry")
            package = Path(__file__).resolve().parents[1]
            profile['p2_source_sha256'] = {str(p.relative_to(package)): hashlib.sha256(p.read_bytes()).hexdigest()
                                         for p in sorted(package.rglob('*.py'))}
            self._files["profile"].write_text(json.dumps(profile, ensure_ascii=False, indent=2), encoding="utf-8")
            with self._files["trace"].open("x", encoding="utf-8") as stream:
                result = run_baseline(task, host.environment,
                                      Budget(steps=2000, calls=10, seconds=self.max_run_seconds, recoveries=1),
                                      config=SupervisorConfig(io_timeout_s=8, cleanup_timeout_s=4,
                                                              poll_interval_s=.05),
                                      cancelled=self._cancel.is_set,
                                      journal=LiveJournal(stream, self._publish),
                                      state_snapshot=getattr(host, "state_snapshot", None),
                                      recovery=self.backend != "p1",
                                      prepare_reference=planner.prepare if planner else None)
            world = host.snapshot()
        except Exception as error:
            code = str(error) if isinstance(error, ValueError) and str(error) == "P1_SOURCE_CHANGED_RESTART_DEMO" else "DEMO_RUN_ERROR"
            result = dict(state="failed", reason=code, calls=0, recoveries=0,
                          verified=[], stop_verified=False, trace=[])
            # Do not publish arbitrary provider paths, errors or tracebacks.
        finally:
            if host is not None:
                try:
                    if world is None:
                        world = host.snapshot()
                    host.close()
                    if hasattr(host, "state_snapshot"):
                        result["state_snapshot"] = host.state_snapshot()
                    if hasattr(host,"io_snapshot"):
                        result["io_workers"] = host.io_snapshot()
                except Exception:
                    result["state"], result["reason"] = "failed", "DEMO_CLEANUP_ERROR"
                    result["stop_verified"] = False
            try:
                target = self._files["result"]
                temporary = target.with_suffix(".json.tmp")
                temporary.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
                temporary.replace(target)
            except OSError:
                result["state"], result["reason"] = "failed", "DEMO_PERSIST_ERROR"
            with self._lock:
                self._host = None
                self._state.update(status=result["state"], phase="FINISHED", world=world,
                                   result={k: v for k, v in result.items() if k != "trace"},
                                   calls=result.get("calls", 0), recoveries=result.get("recoveries", 0),
                                   verified=result.get("verified", []), stop_verified=result.get("stop_verified", False),
                                   wall_elapsed_s=time.monotonic()-self._started)
                self._events.append(dict(event="finished", state=result["state"], reason=result["reason"],
                                         at_s=round(time.monotonic()-self._started, 2)))

    def snapshot(self):
        with self._lock:
            state, host = deepcopy(self._state), self._host
            state["events"] = list(self._events)
            state["backend"] = self.backend
            state["p1_available"] = p1_available()
            if state["status"] in {"starting", "running", "cancelling"}:
                state["wall_elapsed_s"] = time.monotonic()-self._started
            state["downloads"] = {name: path.is_file() for name, path in self._files.items()}
        if host is not None:
            try:
                state["world"] = host.snapshot()
                if hasattr(host, "state_snapshot"):
                    state["telemetry"] = host.state_snapshot()
            except Exception:
                pass
        return state

    def cancel(self, run_id):
        with self._lock:
            if run_id != self._state["run_id"] or self._state["status"] not in {"starting", "running", "cancelling"}:
                raise DemoError("NO_MATCHING_ACTIVE_RUN")
            self._cancel.set()
            self._state["status"] = "cancelling"

    def download(self, kind):
        with self._lock:
            path = self._files.get(kind)
            if path is None or not path.is_file():
                raise DemoError("ARTIFACT_NOT_READY")
            if path.stat().st_size > 16*1024*1024:
                raise DemoError("ARTIFACT_TOO_LARGE")
            return path.read_bytes(), f"{self._state['run_id']}-{path.name}"

    def close(self):
        with self._lock:
            self._closed = True
            self._cancel.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=8)
