"""Small recovery-policy boundary; no environment or movement handles exposed."""


class RuleRecovery:
    policy_id = "bounded-reference-retry-v1"

    def decide(self, context, timeout_s):
        if context["action"].get("reason_code") == "NO_PROGRESS":
            return "RETRY_REFERENCE"
        return "ABORT"
