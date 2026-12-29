"""Runtime boundary shared by the scripted and P1 environment adapters."""
from typing import Protocol


TERMINAL = {"succeeded", "failed", "cancelled", "timed_out", "interrupted"}


class ExecutionError(ValueError):
    def __init__(self, code):
        self.code = code
        super().__init__(code)


class Environment(Protocol):
    episode_id: str

    def bind_task(self, task): ...
    def observe(self, episode_id): ...
    def execute(self, tool, arguments, request_id): ...
    def stop_vehicle(self, request_id, episode_id): ...
