"""Deterministic mission decomposition; no model may invent a checkpoint."""
from dataclasses import dataclass


@dataclass(frozen=True)
class MissionStep:
    step_id: str
    point_id: str
    depends_on: tuple[str, ...]
    completion: str = "execution_succeeded_and_checkpoint_verified"


def decompose(task):
    return tuple(MissionStep(f"visit-{index + 1}", point,
                             (f"visit-{index}",) if index else ())
                 for index, point in enumerate(task.points))
