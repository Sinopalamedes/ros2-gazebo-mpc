"""Stop only this invalid experiment's scheduler; current bounded batch may finish."""
import json
import os
from pathlib import Path
import signal
import time
import argparse

p=argparse.ArgumentParser();p.add_argument('--script',choices=['validate_transport_trace.sh','validate_transport_profile.sh'],default='validate_transport_trace.sh')
p.add_argument('--output',default='reports/transport-trace-20261026/schedule-stop.json');a=p.parse_args()
root=Path(__file__).resolve().parents[1];target=str(root/'scripts'/a.script).encode();found=[]
out=root/a.output
if out.exists():raise SystemExit('Stop already recorded')
for entry in Path('/proc').iterdir():
    if not entry.name.isdigit():continue
    try:
        arguments=(entry/'cmdline').read_bytes().split(b'\0')
        if len(arguments)>=2 and arguments[0] in (b'bash',b'/bin/bash') and arguments[1]==target:found.append(int(entry.name))
    except OSError:pass
if len(found)>1:raise SystemExit('Ambiguous scheduler identity; no signals sent')
for pid in found:os.kill(pid,signal.SIGTERM)
result=dict(scheduler_pids=found,signal='SIGTERM' if found else None,monotonic_s=time.monotonic(),
            reason='LOCALHOST RMW overrides builtin transport selection; current batch may finish, no further invalid comparison scheduling')
out.write_text(json.dumps(result,indent=2));print(json.dumps(result))
