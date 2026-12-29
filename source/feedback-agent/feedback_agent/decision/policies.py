"""Responsibility-separated local agent module."""
import json

class RulePolicy:
    """Deterministic reference policy; never represented as a real model."""
    model_id = "local-rule"

    def __init__(self, recovery=True):
        self.recovery = recovery

    def decide(self, context, timeout_s):
        status = context["last_result"]
        action = context["action"]
        remaining = [p for p in context["task"]["points"] if p not in context["verified"]]
        if not remaining:
            return dict(tool="finish_task", arguments={"task_id": context["task"]["task_id"]})
        point = remaining[0]
        if action and action["state"] in ("accepted", "running"):
            return dict(tool="get_action", arguments={"action_id": action["action_id"]})
        if action and action["state"] == "failed":
            if status.get("inspection") == "blocked" and self.recovery:
                return dict(tool="request_replan", arguments={"action_id": action["action_id"]})
            if status.get("inspection") in ("blocked", "unknown"):
                return dict(tool="stop_vehicle", arguments={})
            return dict(tool="inspect_checkpoint", arguments={"point_id": point})
        if action and action["state"] == "succeeded" and action["point_id"] == point:
            return dict(tool="inspect_checkpoint", arguments={"point_id": point})
        return dict(tool="navigate_to", arguments={"point_id": point})


class JsonModel:
    """Inject a provider transport: call(payload, timeout_s) -> JSON string.

    The transport must enforce its own network deadline. No credentials are
    accepted here and raw provider errors/responses are never written to traces.
    """
    model_id = "injected-json-model"

    def __init__(self, transport):
        self.transport = transport

    def decide(self, context, timeout_s):
        return json.loads(self.transport(context, timeout_s))


