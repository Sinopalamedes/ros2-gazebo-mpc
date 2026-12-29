"""Wall-clock execution budget, separate from service standby and source freshness."""


class RunnerWallBudget:
    def __init__(self, serve, started, limit_s=180.):
        self.serve = serve
        self.started = started
        self.limit_s = limit_s
        self.action_id = None
        self.action_started = None

    def expired(self, now, active_id):
        if not self.serve:
            return now - self.started > self.limit_s
        if active_id is None:
            self.action_id = self.action_started = None
            return False
        if active_id != self.action_id:
            self.action_id, self.action_started = active_id, now
        return now - self.action_started > self.limit_s
