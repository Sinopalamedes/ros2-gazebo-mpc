"""Per-checkpoint planning for the owned, static-map mathematical demo."""
from copy import deepcopy

from ..planning.reference import ReferenceCatalog
from ..planning.search import search


class PlannedReferences:
    def __init__(self, environment, targets, grid, vehicle, *, cancelled=lambda: False):
        self.environment = environment
        self.targets, self.grid, self.vehicle = map(deepcopy, (targets, grid, vehicle))
        self.cancelled = cancelled

    def prepare(self, point_id, observation):
        if self.cancelled():
            return dict(status="not_found", reason="PLAN_CANCELLED")
        if observation.get("validity") != "valid" or observation.get("frame_id") != "world":
            raise ValueError("INVALID_OBSERVATION")
        state = observation["vehicle_state"]
        start = [state[k] for k in ("x_m", "y_m", "yaw_rad")]
        plan = search(self.grid, self.vehicle, start, self.targets[point_id])
        # This callback never sends motion. The supervisor rechecks cancellation
        # and state after it returns, before creating any execution intent.
        if self.cancelled():
            return dict(status="not_found", reason="PLAN_CANCELLED")
        if plan["status"] == "found":
            self.environment.references = ReferenceCatalog({point_id: [p[:2] for p in plan["poses"]]})
        return dict(plan, point_id=point_id, start_observation_id=observation["observation_id"],
                    start_pose=start, goal_xy_m=deepcopy(self.targets[point_id]))
