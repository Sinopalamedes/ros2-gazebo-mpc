"""Bounded, read-only P1 telemetry. No motion handles or environment truth.

Receipt age is local and is not refreshed by a repeated sample. This is an
in-process development monitor, not a remote watchdog or a hard real-time guard.
"""
from collections import OrderedDict
from copy import deepcopy
import math
import threading
import time


def positive(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


class ObservationStore:
    def __init__(self, run_id, episode_id, *, max_age_s=2.0, capacity=64, clock=time.monotonic):
        if (not all(isinstance(v, str) and v for v in (run_id, episode_id))
                or not positive(max_age_s) or type(capacity) is not int or not 1 <= capacity <= 1024):
            raise ValueError("INVALID_STATE_CONFIG")
        self.run_id, self.episode_id = run_id, episode_id
        self.max_age_s, self.capacity, self.clock = max_age_s, capacity, clock
        self._lock = threading.Lock()
        self._samples = OrderedDict()
        self._latest = None
        self._received = None
        self._revision = 0
        self._error = "NO_OBSERVATION"
        self._fatal = False

    def fail(self, code=None):
        # Raw provider exception messages may contain paths/credentials.
        with self._lock:
            if not self._fatal:
                if code in {"STALE_EPISODE", "OBSERVATION_CONFLICT"}:
                    self._fatal = True
                    self._error = code
                else:
                    self._error = "OBSERVATION_UNAVAILABLE"

    def publish(self, value):
        with self._lock:
            if self._fatal:
                return False
            if (not isinstance(value, dict)
                    or (value.get("run_id"), value.get("episode_id")) != (self.run_id, self.episode_id)):
                self._fatal = True
                self._error = "STALE_EPISODE"
                return False
            try:
                state = {k: value["vehicle_state"][k] for k in ("x_m", "y_m", "yaw_rad", "speed_mps")}
                stamp = value["sim_time_s"]
                sample_id = value["observation_id"]
                if (value.get("contract_version") != "0.1" or value.get("frame_id") != "world"
                        or value.get("validity") != "valid"
                        or not isinstance(sample_id, str) or not 1 <= len(sample_id) <= 128
                        or any(type(v) not in (int, float) or not math.isfinite(v) for v in (*state.values(), stamp))
                        or stamp < 0 or state["speed_mps"] < 0):
                    raise ValueError()
            except (KeyError, TypeError, ValueError):
                self._error = "INVALID_OBSERVATION"
                return False
            # Only public, explicitly whitelisted fields enter snapshots.
            sample = dict(run_id=self.run_id, episode_id=self.episode_id, contract_version="0.1",
                          observation_id=sample_id, sim_time_s=stamp, frame_id="world",
                          vehicle_state=state, validity="valid", source_refs=["p1-observe"])
            if sample_id in self._samples:
                if sample != self._samples[sample_id]:
                    self._error = "OBSERVATION_CONFLICT"
                    self._fatal = True
                # Identical old data cannot clear a failure or renew its TTL.
                return False
            if self._latest and stamp <= self._latest["sim_time_s"]:
                self._error = "OBSERVATION_TIME_NOT_ADVANCING"
                self._fatal = True
                return False
            now = self.clock()
            self._samples[sample_id] = deepcopy(sample)
            while len(self._samples) > self.capacity:
                self._samples.popitem(last=False)
            self._received = now
            self._latest = dict(sample, received_monotonic_s=now)
            self._revision += 1
            self._error = None
            return True

    def snapshot(self):
        with self._lock:
            age = None if self._received is None else max(0.0, self.clock()-self._received)
            error = self._error or ("STALE_OBSERVATION" if age is not None and age > self.max_age_s else None)
            return dict(schema_version="p2-state-0.1", revision=self._revision,
                        run_id=self.run_id, episode_id=self.episode_id,
                        observation=deepcopy(self._latest), age_s=age,
                        usable=self._latest is not None and error is None, error_code=error,
                        retained_samples=len(self._samples),
                        environment=dict(status="unknown", map_revision=None, obstacles=None))


class ObservationMonitor:
    def __init__(self, source, run_id, episode_id, *, interval_s=.1, max_age_s=2.0, on_sample=None):
        if not positive(interval_s):
            raise ValueError("INVALID_STATE_CONFIG")
        self.store = ObservationStore(run_id, episode_id, max_age_s=max_age_s)
        self._source, self.interval_s = source, interval_s
        self._on_sample = on_sample
        self._stop = threading.Event()
        self._attempted = threading.Event()
        self._thread = threading.Thread(target=self._collect, daemon=True, name="p2-observation")
        self._started = False

    def start(self):
        if self._started:
            raise ValueError("MONITOR_ALREADY_STARTED")
        self._started = True
        self._thread.start()

    def _collect(self):
        while not self._stop.is_set():
            try:
                value = self._source()
                # A late read after close cannot publish a new snapshot.
                if not self._stop.is_set():
                    accepted=self.store.publish(value)
                    if accepted and self._on_sample is not None:
                        try:self._on_sample(self.store.snapshot()['observation'])
                        except Exception:pass  # A presentation hook must not invalidate telemetry.
            except Exception as error:
                if not self._stop.is_set():
                    self.store.fail(getattr(error,"code",None))
            finally:
                self._attempted.set()
            self._stop.wait(self.interval_s)

    def wait_initial(self, timeout_s=1.2):
        if not positive(timeout_s):
            raise ValueError("INVALID_STATE_CONFIG")
        return self._attempted.wait(timeout_s)

    def snapshot(self):
        result = self.store.snapshot()
        result["collector"] = dict(running=self._thread.is_alive() and not self._stop.is_set(),
                                   worker_alive=self._thread.is_alive(), interval_s=self.interval_s,
                                   stop_requested=self._stop.is_set())
        if self._stop.is_set():
            result["usable"] = False
            result["error_code"] = "COLLECTOR_STOPPED"
        return result

    def close(self, timeout_s=1.2):
        if not positive(timeout_s):
            raise ValueError("INVALID_STATE_CONFIG")
        self._stop.set()
        if self._started:
            self._thread.join(timeout_s)
        return not self._thread.is_alive()
