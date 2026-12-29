"""Read-only audit of this project's launch tags; does not terminate anything."""
import json
import os
from pathlib import Path
from cleanup_runtime import owned_processes

root = Path(__file__).resolve().parents[1]
active = {}
for directory in (root/'runs/instances').glob('launch-*'):
    pids = owned_processes(directory.name, {os.getpid(), os.getppid()})
    if pids:
        active[directory.name] = pids
report = dict(active_owned_pids=active, passed_no_active_instances=not active)
destination = root/'reports/control-iteration-20261025/process-audit.json'
destination.write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(report))
raise SystemExit(1 if active else 0)
