"""Responsibility-separated local agent module."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Budget:
    steps: int = 30
    calls: int = 10
    seconds: float = 5.0
    recoveries: int = 1

    def __post_init__(self):
        for value in (self.steps, self.calls, self.recoveries):
            if type(value) is not int or value < 0:
                raise ValueError("INVALID_BUDGET")
        if not math.isfinite(self.seconds) or self.seconds <= 0:
            raise ValueError("INVALID_BUDGET")


