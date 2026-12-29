"""Read-only identity/cleanup audit of final defaults and actual fault probes."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
out=root/'reports/speed-tracking-iteration-20261026'
destination=out/'final-audit.json'
if destination.exists():raise SystemExit('refuse overwrite')
stage=json.loads((root/'reports/speed-tracking-acceptance-20261026/summary.json').read_text())
default=json.loads((root/'reports/speed-tracking-iteration-20261026-default/matrix.json').read_text())
records=[]
evidence={}
for item in default:
    run=root/item['run_dir'];report=item['report'];manifest=json.loads((run/'manifest.json').read_text())
    checks=dict(execution=item['exit_code']==0 and report['status']['state']=='succeeded',stopped=report['stop_verified'],
                lateral=report['lateral_rms_m']<=.06 and report['max_cross_track_error_m']<=.15,
                timing=report['max_control_round_trip_s']<.08,
                default=manifest['controller_settings']=={},source=manifest['source_sha256']==stage['plan']['source_sha256'],
                cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
    records.append(dict(case=item['case'],run_dir=item['run_dir'],checks=checks,passed=all(checks.values())))
for name in ('mpc_pause','bridge_pause'):
    result=json.loads((root/f'reports/speed-tracking-iteration-20261026-{name}/report.json').read_text())
    run=root/result['run_dir'];manifest=json.loads((run/'manifest.json').read_text())
    checks=dict(probe=result['passed'] and result['probe_thread_joined'] and not result['probe_thread_errors'],
                candidate=manifest['controller_settings']=={'reference_mode':'arc_length'},
                source=manifest['source_sha256']==stage['plan']['source_sha256'],
                cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
    records.append(dict(case=name,run_dir=result['run_dir'],checks=checks,passed=all(checks.values())))
for directory in [root/r['run_dir'] for r in stage['results']+records]:
    for name in ('manifest.json','report.json','trajectory.jsonl'):
        file=directory/name
        evidence[str(file.relative_to(root))]=hashlib.sha256(file.read_bytes()).hexdigest()
result=dict(passed=all(r['passed'] for r in records),records=records,evidence_sha256=evidence,
            candidate_strict_stage_passed=stage['passed'])
destination.write_text(json.dumps(result,indent=2))
print(json.dumps(dict(default_and_real_fault_audit_passed=result['passed'],candidate_strict_stage_passed=stage['passed'])))
