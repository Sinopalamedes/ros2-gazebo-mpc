"""Read-only audit of tagged native MPC executable and its actually mapped library."""
import argparse
import hashlib
import json
from pathlib import Path
import time
from cleanup_runtime import owned_processes

p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--timeout',type=float,default=20);a=p.parse_args()
root=Path(__file__).resolve().parents[1];output=Path(a.output)
if output.exists():raise SystemExit('Refusing to overwrite native loading audit')
deadline=time.monotonic()+a.timeout
while time.monotonic()<deadline:
    result=None
    for runtime in (root/'runs/instances').glob('launch-*'):
        identity=runtime/'mpc-node-implementation.json'
        if not identity.exists():continue
        for pid in owned_processes(runtime.name,set()):
            try:
                executable=Path(f'/proc/{pid}/exe').resolve(strict=True)
                if executable!=runtime/'vehicle-mpc-node':continue
                lines=Path(f'/proc/{pid}/maps').read_text().splitlines()
                libraries={line.split()[-1] for line in lines if 'libvehicle_baseline_core.so' in line}
                if not libraries:continue
                expected=json.loads(identity.read_text())['runtime_artifacts']
                checks={name:hashlib.sha256((runtime/name).read_bytes()).hexdigest()==digest for name,digest in expected.items()}
                passed=libraries=={str(runtime/'libvehicle_baseline_core.so')} and all(checks.values())
                result=dict(passed=passed,pid=pid,runtime_dir=str(runtime),executable=str(executable),
                            mapped_libraries=sorted(libraries),artifact_matches=checks)
            except (OSError,ValueError):continue
            break
        if result:break
    if result:
        output.write_text(json.dumps(result,indent=2));print(json.dumps(result));raise SystemExit(0 if result['passed'] else 1)
    time.sleep(.05)
raise SystemExit('No active native MPC process with mapped library within timeout')
