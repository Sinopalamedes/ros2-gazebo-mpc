"""Responsibility-separated local agent module."""
from dataclasses import dataclass
import re

POINTS = ("A", "B", "C")

def parse_task(text):
    """Deliberately small grammar: ambiguous input never triggers motion."""
    if not isinstance(text, str):
        raise ValueError("INVALID_TASK")
    match = re.fullmatch(r"(?:前往|到达|检查)\s*([ABC])(?:\s*(?:然后|再|、)\s*([ABC]))*[。！]?", text.strip())
    if not match:
        raise ValueError("AMBIGUOUS_OR_INVALID_TASK")
    points = tuple(re.findall(r"[ABC]", text))
    if len(set(points)) != len(points):
        raise ValueError("DUPLICATE_TARGET")
    return Task("task-1", points)


@dataclass(frozen=True)
class Task:
    task_id: str
    points: tuple[str, ...]


