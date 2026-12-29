"""Audit complete native baseline service and compatibility checks from saved evidence."""
import hashlib
import json
from pathlib import Path
import shutil
import zipfile
from audit_control_run import analyze

root=Path(__file__).resolve().parents[1];prefix='native-node-stage-20261026'
out=root/'reports'/f'{prefix}-final';out.mkdir(exist_ok=False)
package=root/'src/vehicle_execution';digest=hashlib.sha256()
for file in sorted(package.rglob('*.py')):
    digest.update(file.relative_to(package).as_posix().encode());digest.update(file.read_bytes())
source=digest.hexdigest();checks=[]
identity=json.loads((root/'cpp/build/build-manifest.json').read_text())
reasons={'cancel':'CANCEL_REQUESTED','timeout':'EXECUTION_TIMEOUT','blocked':'NO_PROGRESS',
         'no_progress':'NO_PROGRESS','invalid_observation':'STALE_OBSERVATION','solver_failed':'SOLVER_FAILED'}
for group in ('matrix','python','qp-four','qp-five','mixed'):
    rows=json.loads((root/f'reports/{prefix}-{group}/matrix.json').read_text())
    assert len(rows)==({'matrix':9,'mixed':1}.get(group,2))
    for row in rows:
        run=root/row['run_dir'];manifest=json.loads((run/'manifest.json').read_text());runtime=Path(manifest['runtime_dir'])
        audit=analyze(run);normal=row['case'].startswith('normal_')
        native=group in ('matrix','mixed');node=manifest['mpc_node_implementation']
        provenance=manifest['source_sha256']==source and node['backend']==('cpp' if native else 'python')
        if native:
            provenance &= node['sources']==identity['sources']
            for name,expected in node['runtime_artifacts'].items():
                provenance &= hashlib.sha256((runtime/name).read_bytes()).hexdigest()==expected
            with zipfile.ZipFile(runtime/'mpc-node-source.zip') as archive:
                provenance &= archive.testzip() is None and all(hashlib.sha256(archive.read(n)).hexdigest()==d for n,d in node['sources'].items())
        guard=manifest['actuator_implementation'];core=manifest['mpc_core_implementation']
        provenance &= guard['backend']==('cpp' if group=='matrix' else 'python')
        provenance &= core['backend']==('cpp' if native else 'python')
        if native:
            provenance &= hashlib.sha256((runtime/'libvehicle_baseline_core.so').read_bytes()).hexdigest()==core['binary_sha256']
        if group=='matrix':
            provenance &= hashlib.sha256((runtime/'vehicle-actuator-guard').read_bytes()).hexdigest()==guard['binary_sha256']
        trajectory=[json.loads(s) for s in (run/'trajectory.jsonl').read_text().splitlines()]
        times=[r['diagnostic']['control_round_trip_s'] for r in trajectory if 'control_round_trip_s' in r['diagnostic']]
        successful=[r for r in trajectory if r['diagnostic'].get('solver_status')=='finite_candidates_optimal']
        tests=dict(expected_result=row['exit_code']==0 and audit['status']['reason_code']==reasons.get(row['case'],'GOAL_VERIFIED'),
                   stopped=audit['stop_verified'],metrics=audit['online_offline_max_delta_m']<1e-10,
                   quality=not normal or (audit['lateral_rms_m']<=.06 and audit['lateral_max_m']<=.15),
                   timing=not normal or (bool(times) and max(times)<.08),provenance=bool(provenance),
                   native_diagnostics=not native or (bool(successful) and all(r['diagnostic'].get('node_implementation')=='cpp' for r in successful)),
                   cleanup=not json.loads((runtime/'cleanup.json').read_text())['remaining_pids'])
        checks.append(dict(group=group,case=row['case'],run_dir=row['run_dir'],tests=tests,
                           rms_m=audit['lateral_rms_m'],max_m=audit['lateral_max_m'],
                           max_round_trip_s=max(times) if times else None,passed=all(tests.values())))
integration={name:json.loads((root/f'reports/{prefix}-{name}/report.json').read_text()) for name in ('mpc-pause','bridge-pause','http','lifecycle')}
loading=json.loads((root/f'reports/{prefix}/actual-loading.json').read_text())
options=json.loads((root/f'reports/{prefix}/launch-options.json').read_text())
passed=all(c['passed'] for c in checks) and all(r['passed'] for r in integration.values()) and loading['passed'] and options['passed']
native_verified=all(c['passed'] for c in checks if c['group'] in ('matrix','mixed')) and all(r['passed'] for r in integration.values()) and loading['passed'] and options['passed']
result=dict(passed=passed,python_source_sha256=source,native_build=identity,matrix_checks=checks,
            native_service_verified=native_verified,compatibility_passed=all(c['passed'] for c in checks if c['group'] not in ('matrix','mixed')),
            matrix_cases=len(checks),integration_passed={k:v['passed'] for k,v in integration.items()},
            http_checks=len(integration['http']['checks']),actual_loading=loading,launch_options=options,
            known_limits=['Baseline only; QP and execution state machine remain Python',
                          'ISSUE-029 rare soft-real-time timeout remains unresolved',
                          'No real-vehicle or hard-real-time claim; defaults remain Python'])
(out/'summary.json').write_text(json.dumps(result,indent=2))
(out/'review.md').write_text(f"# Native ROS baseline service review\n\nStrict stage passed: **{passed}**. Native service checks verified: **{native_verified}**. {len(checks)} real cases, native pause/bridge protection, {result['http_checks']} HTTP checks and lifecycle checks.\n\nThe Python four-state QP B compatibility run exceeded 80ms and stopped; it remains failed. Its callback arrived ~233ms after client start, before any solver call. Do not call the entire compatibility stage passed.\n\nActual executable and shared-library mapping were verified against per-instance artifacts. Baseline service, TF and candidate calculation are native; execution remains Python and QP is not migrated. Default remains Python.\n\nKnown timing issue ISSUE-029 is unresolved; this finite sample is not hard-real-time evidence. See summary.json and original failed prototype readiness report.\n")
for name in ('unit-tests.log','unit-tests-windows.log','build.log','actual-loading.json'):
    shutil.copy2(root/f'reports/{prefix}'/name,out/name)
with zipfile.ZipFile(out/'source.zip','x',zipfile.ZIP_DEFLATED) as archive:
    for folder in ('src','cpp','scripts','tests','configs','description','docs'):
        for file in (root/folder).rglob('*'):
            if file.is_file() and '__pycache__' not in file.parts and not (folder=='cpp' and 'build' in file.relative_to(root/'cpp').parts):
                archive.write(file,file.relative_to(root))
    for name in ('AGENTS.md','README.md'):archive.write(root/name,name)
print(json.dumps(dict(passed=passed,matrix_cases=len(checks),http_checks=result['http_checks'])))
raise SystemExit(0 if passed else 1)
