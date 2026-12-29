"""Responsibility-separated local agent module."""
from dataclasses import dataclass, field
from copy import deepcopy
import math

@dataclass
class EvidenceStore:
    episode_id: str
    ttl: float = 10.0
    records: list = field(default_factory=list)
    max_records: int = 128

    def __post_init__(self):
        if (type(self.max_records) is not int or self.max_records < 1
                or type(self.ttl) not in (int, float) or not math.isfinite(self.ttl) or self.ttl <= 0):
            raise ValueError("INVALID_EVIDENCE_LIMIT")

    def add(self, key, value, source, observed_at, episode_id, kind="fact", sample_id=None):
        if episode_id != self.episode_id:
            raise ValueError("STALE_EPISODE")
        if kind not in ("fact", "hypothesis") or not source or not math.isfinite(observed_at):
            raise ValueError("INVALID_EVIDENCE")
        # A changing vehicle snapshot is not a contradictory timeless fact.
        sample_id = (sample_id or source) if key == "vehicle_state" else None
        if key == "vehicle_state" and any(r["key"] == key and r.get("sample_id") == sample_id
                                           and r["value"] == value and r["kind"] == kind for r in self.records):
            return
        self.records.append(dict(key=key, value=deepcopy(value), source=source,
                                 observed_at=observed_at, episode_id=episode_id, kind=kind, sample_id=sample_id))
        del self.records[:-self.max_records]

    def context(self, now):
        result = []
        for record in self.records:
            item = deepcopy(record)
            item["validity"] = "valid" if 0 <= now - item["observed_at"] <= self.ttl else "stale"
            if item["kind"] == "fact" and item["validity"] == "valid":
                if any(other["key"] == item["key"] and other["kind"] == "fact"
                       and (item["key"] != "vehicle_state" or other.get("sample_id") == item.get("sample_id"))
                       and other["value"] != item["value"]
                       and 0 <= now - other["observed_at"] <= self.ttl for other in self.records):
                    item["validity"] = "conflict"
            result.append(item)
        return result

    def reset(self, episode_id):
        self.episode_id = episode_id
        self.records.clear()


