"""Audit completed MVP matrices against existing gates and freeze their source."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import zipfile

from audit_control_run import analyze
from cleanup_runtime import owned_processes

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = {**{f'normal_{name}': ('succeeded', 'GOAL_VERIFIED') for name in 'ABC'},
            'cancel': ('cancelled', 'CANCEL_REQUESTED'),
            'timeout': ('timed_out', 'EXECUTION_TIMEOUT'),
            'blocked': ('failed', 'NO_PROGRESS'), 'no_progress': ('failed', 'NO_PROGRESS'),
            'invalid_observation': ('failed', 'STALE_OBSERVATION'),
            'solver_failed': ('failed', 'SOLVER_FAILED')}


def assess(case, exit_code, report, audit, cleanup_verified, profile):
    failures = []
    status = report.get('status', {})
    if case not in EXPECTED:
        failures.append('unknown_case')
    elif (status.get('state'), status.get('reason_code')) != EXPECTED[case]:
        failures.append('unexpected_terminal')
    if exit_code != 0:
        failures.append('process_failed')
    if report.get('stop_verified') is not True:
        failures.append('stop_unverified')
    if not cleanup_verified:
        failures.append('cleanup_unverified')
    speed = (report.get('final_state') or {}).get('speed_mps')
    if speed is None or not math.isfinite(speed) or abs(speed) > profile['arrival']['speed_mps']:
        failures.append('final_speed_invalid')
    if not audit.get('samples'):
        failures.append('missing_samples')
    delta = audit.get('online_offline_max_delta_m')
    if delta is None or not math.isfinite(delta) or delta > profile['numerical_tolerance']:
        failures.append('metric_recalculation_mismatch')
    timing = audit.get('timing', {}).get('control_round_trip_s', {})
    maximum = timing.get('max_s')
    if not timing.get('samples') or maximum is None or not math.isfinite(maximum):
        failures.append('missing_control_timing')
    elif maximum > profile['timing']['round_trip_s']:
        failures.append('control_budget_exceeded')
    if case.startswith('normal_'):
        for field, limit in [('lateral_rms_m', profile['normal']['lateral_rms_m']),
                             ('lateral_max_m', profile['normal']['lateral_max_m'])]:
            value = audit.get(field)
            if value is None or not math.isfinite(value) or value > limit:
                failures.append(field + '_exceeded')
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrices', nargs='+', required=True, help='Project-relative matrix directories')
    parser.add_argument('--label', required=True, help='New directory under reports')
    args = parser.parse_args()
    destination = (ROOT / 'reports' / args.label).resolve()
    if not destination.is_relative_to(ROOT / 'reports') or destination == ROOT / 'reports':
        parser.error('label must locate a new directory within reports')
    destination.mkdir(parents=True, exist_ok=False)
    profile = json.loads((ROOT / 'configs/quality-profile.json').read_text())
    (destination / 'quality-profile.json').write_text(json.dumps(profile, indent=2))
    source = []
    digest = hashlib.sha256()
    package = ROOT / 'src/vehicle_execution'
    for path in sorted(package.rglob('*.py')):
        digest.update(path.relative_to(package).as_posix().encode())
        digest.update(path.read_bytes())
    with zipfile.ZipFile(destination / 'source.zip', 'x', zipfile.ZIP_DEFLATED) as archive:
        for folder in ('src', 'scripts', 'tests', 'configs', 'description', 'simulation'):
            for path in sorted((ROOT / folder).rglob('*')):
                if path.is_file() and '__pycache__' not in path.parts:
                    name = path.relative_to(ROOT).as_posix()
                    source.append({'path': name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
                    archive.write(path, name)
    (destination / 'source-files.json').write_text(json.dumps(source, indent=2))
    cases = []
    for matrix_name in args.matrices:
        directory = (ROOT / matrix_name).resolve()
        matrix = json.loads((directory / 'matrix.json').read_text())
        seen = [row['case'] for row in matrix]
        if sorted(seen) != sorted(EXPECTED):
            cases.append({'matrix': matrix_name, 'failures': ['incomplete_or_duplicate_cases']})
        for row in matrix:
            entry = {'matrix': matrix_name, 'case': row['case'], 'run_dir': row.get('run_dir')}
            try:
                run = ROOT / row['run_dir']
                manifest = json.loads((run / 'manifest.json').read_text())
                report = json.loads((run / 'report.json').read_text())
                audit = analyze(run)
                runtime = Path(manifest['runtime_dir'])
                cleanup = json.loads((runtime / 'cleanup.json').read_text())
                remaining = owned_processes(manifest['launch_id'], {os.getpid(), os.getppid()})
                cleanup_verified = cleanup.get('remaining_pids') == [] and not remaining
                failures = assess(row['case'], row['exit_code'], report, audit, cleanup_verified, profile)
                if manifest['source_sha256'] != digest.hexdigest():
                    failures.append('source_mismatch')
                entry.update(run_id=manifest['run_id'], episode_id=manifest['episode_id'],
                             action_id=report['status']['action_id'], launch_id=manifest['launch_id'],
                             stop_verified=report['stop_verified'], cleanup_verified=cleanup_verified,
                             status=report['status'], failures=failures, metrics=audit)
                files = list(run.glob('*.json')) + list(run.glob('*.jsonl'))
                files += [directory / (row['case'] + '.log'), runtime / 'cleanup.json']
                entry['artifacts'] = [{'path': str(path.relative_to(ROOT)),
                                       'sha256': hashlib.sha256(path.read_bytes()).hexdigest()} for path in files]
            except (OSError, ValueError, KeyError, TypeError) as error:
                entry['failures'] = ['incomplete_evidence:' + type(error).__name__]
            cases.append(entry)
    passed = bool(cases) and all(not row['failures'] for row in cases)
    result = {'schema_version': 'project01-mvp-acceptance/v1', 'passed': passed,
              'artifact_path_base': 'vehicle-execution project root',
              'source_sha256': digest.hexdigest(), 'cases': cases,
              'passed_cases': sum(not row['failures'] for row in cases), 'total': len(cases)}
    (destination / 'acceptance.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': passed, 'passed_cases': result['passed_cases'], 'total': len(cases)}))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
