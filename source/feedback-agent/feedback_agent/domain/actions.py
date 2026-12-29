"""Responsibility-separated local agent module."""
from .tasks import POINTS

TOOLS = {"observe": (), "navigate_to": ("point_id",),
         "inspect_checkpoint": ("point_id",), "get_action": ("action_id",),
         "cancel_action": ("action_id",), "request_replan": ("action_id",),
         "stop_vehicle": (), "finish_task": ("task_id",)}

def validate_decision(value, *, allowed_points=POINTS):
    if not isinstance(value, dict) or set(value) != {"tool", "arguments"}:
        raise ValueError("INVALID_DECISION")
    tool, args = value["tool"], value["arguments"]
    if not isinstance(tool, str) or tool not in TOOLS or not isinstance(args, dict):
        raise ValueError("INVALID_TOOL")
    if set(args) != set(TOOLS[tool]) or any(not isinstance(v, str) or not v for v in args.values()):
        raise ValueError("INVALID_ARGUMENT")
    if "point_id" in args and args["point_id"] not in allowed_points:
        raise ValueError("UNKNOWN_TARGET")
    return tool, args


