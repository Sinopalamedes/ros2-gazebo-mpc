"""Append-only run journal and read-only playback; never resumes motion."""
import json
from pathlib import Path


class Recorder:
    def __init__(self, engine, directory):
        self.engine = engine
        self.directory = engine.save(directory, [])
        self.event_count = 0
        self.closed = False
        self.flush_events()
        self._lifecycle("running")

    def _lifecycle(self, status):
        with (self.directory / "lifecycle.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"state": status, "sim_time_s": self.engine.sim_time}) + "\n")

    def flush_events(self):
        with (self.directory / "events.jsonl").open("a", encoding="utf-8") as stream:
            for event in self.engine.events[self.event_count:]:
                stream.write(json.dumps(event) + "\n")
        self.event_count = len(self.engine.events)

    def append(self, row):
        if self.closed:
            raise ValueError("recorder already closed")
        with (self.directory / "trajectory.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, allow_nan=False) + "\n")
        self.flush_events()

    def close(self, status):
        if not self.closed:
            self.flush_events()
            self._lifecycle(status)
            self.closed = True


def read_rows(path):
    """Ignore only an incomplete final line after a process crash."""
    lines = Path(path).read_text(encoding="utf-8").splitlines(keepends=True)
    rows = []
    for index, line in enumerate(lines):
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            if index != len(lines)-1 or line.endswith("\n"):
                raise
    return rows


def replay(directory, at=None):
    directory = Path(directory)
    lifecycle = read_rows(directory / "lifecycle.jsonl") if (directory / "lifecycle.jsonl").exists() else []
    rows = read_rows(directory / "trajectory.jsonl")
    interrupted = not lifecycle or lifecycle[-1]["state"] == "running"
    selected = [row for row in rows if at is None or row["observation"]["sim_time_s"] <= at]
    return {"manifest": json.loads((directory / "manifest.json").read_text(encoding="utf-8")),
            "state": "interrupted" if interrupted else lifecycle[-1]["state"],
            "motion_resumed": False, "events": read_rows(directory / "events.jsonl"),
            "observation": selected[-1]["observation"] if selected else None, "samples": len(rows)}
