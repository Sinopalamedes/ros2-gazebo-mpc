"""Audit an older frozen stage without assigning current source/build to old results."""
import hashlib
import json
from pathlib import Path
import shutil
import zipfile
from audit_control_run import analyze

root=Path(__file__).resolve().parents[1]
prefix='cpp-core-batchtf-20261026'
out=root/'reports'/f'{prefix}-review';out.mkdir(exist_ok=False)
acceptance=json.loads((root/f'reports/{prefix}-acceptance/summary.json').read_text())
source=acceptance['source_sha256'];checks=[]
for group in ('default','native','mixed','qp-four','qp-five'):
    rows=json.loads((root/f'reports/{prefix}-{group}/matrix.json').read_text())
    for row in rows:
        run=root/row['run_dir'];manifest=json.loads((run/'manifest.json').read_text());runtime=Path(manifest['runtime_dir'])
        audit=analyze(run);normal=row['case'].startswith('normal_')
        native_core=group in ('native','mixed');native_guard=group=='native';artifacts=[]
        for key,required,name,archive in (
            ('mpc_core_implementation',native_core,'libvehicle_baseline_core.so','mpc-core-source.zip'),
            ('actuator_implementation',native_guard,'vehicle-actuator-guard','guard-source.zip')):
            identity=manifest[key]
            valid=identity['backend']==('cpp' if required else 'python')
            if required:
                valid &= hashlib.sha256((runtime/name).read_bytes()).hexdigest()==identity['binary_sha256']
                with zipfile.ZipFile(runtime/archive) as z:
                    valid &= z.testzip() is None and all(hashlib.sha256(z.read(n)).hexdigest()==d for n,d in identity['sources'].items())
            artifacts.append(bool(valid))
        timing=[json.loads(line)['diagnostic'].get('control_round_trip_s') for line in (run/'trajectory.jsonl').read_text().splitlines()]
        timing=[t for t in timing if t is not None]
        tests=dict(execution=row['exit_code']==0,stopped=audit['stop_verified'],
            source=manifest['source_sha256']==source,native_provenance=all(artifacts),
            metrics=audit['online_offline_max_delta_m']<1e-10,
            quality=not normal or (audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15),
            timing=not normal or (bool(timing) and max(timing)<.08),
            cleanup=not json.loads((runtime/'cleanup.json').read_text())['remaining_pids'])
        checks.append(dict(group=group,case=row['case'],run_dir=row['run_dir'],tests=tests,passed=all(tests.values())))
faults={name:json.loads((root/f'reports/{prefix}-{name}/report.json').read_text())['passed'] for name in ('mpc-pause','bridge-pause','http')}
failed=[r for r in acceptance['results'] if not r['passed']]
result=dict(source_sha256=source,matrix_cases=len(checks),matrix_passed=all(c['passed'] for c in checks),
    matrix_checks=checks,integration=faults,candidate_acceptance_passed=acceptance['passed'],
    strict_all_acceptance_passed=not failed,acceptance_cases=acceptance['case_count'],acceptance_failures=failed,
    strict_stage_passed=all(c['passed'] for c in checks) and all(faults.values()) and not failed,
    limitation='Historical artifacts audited directly; current environment/tests/build are not substituted for old evidence.')
(out/'summary.json').write_text(json.dumps(result,indent=2))
shutil.copy2(root/f'reports/{prefix}-acceptance/source.zip',out/'frozen-python-source.zip')
(out/'review.md').write_text(f"# Historical core and batch-TF review\n\n39 matrix cases passed: {result['matrix_passed']}. Integration: {all(faults.values())}.\n\nCandidate acceptance: {acceptance['passed']}; strict all-24 acceptance: {not failed}. The failed comparator remains failed, so strict stage passed is {result['strict_stage_passed']}.\n\nSee acceptance_failures and original run timelines. Source `{source}` is copied from the frozen stage, not current files. Native source/binary snapshots were checked in each runtime.\n")
print(json.dumps({k:v for k,v in result.items() if k not in ('matrix_checks','acceptance_failures')}))
