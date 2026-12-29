"""Capture development build load intervals for concurrent availability diagnosis."""
import argparse
import json
from pathlib import Path
import subprocess
import time

p=argparse.ArgumentParser();p.add_argument('--label',required=True);a=p.parse_args()
root=Path(__file__).resolve().parents[1];out=root/'reports'/a.label;out.mkdir(exist_ok=False)
record=dict(kind='native_build',started_monotonic_s=time.monotonic(),command=['bash','scripts/build_cpp.sh'])
(out/'timeline.json').write_text(json.dumps(record,indent=2))
with (out/'build.log').open('w') as stream:
    result=subprocess.run(record['command'],cwd=root,stdout=stream,stderr=subprocess.STDOUT)
record.update(ended_monotonic_s=time.monotonic(),exit_code=result.returncode)
(out/'timeline.json').write_text(json.dumps(record,indent=2));print(json.dumps(record))
raise SystemExit(result.returncode)
