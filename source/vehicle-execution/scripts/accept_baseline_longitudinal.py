"""Fixed nominal acceptance; retains every failure, never retries until pass."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from vehicle_execution.control.longitudinal_metrics import summarize
from audit_control_run import analyze


def main():
    out = root/'reports/baseline-longitudinal-20261026'
    out.mkdir(exist_ok=False)
    config_path = root/'configs/baseline-longitudinal.json'
    plan = json.loads(config_path.read_text())
    digest = hashlib.sha256()
    for file in sorted((root/'src/vehicle_execution').rglob('*.py')):
        digest.update(file.relative_to(root/'src/vehicle_execution').as_posix().encode())
        digest.update(file.read_bytes())
    plan['source_sha256'] = digest.hexdigest()
    plan['config_sha256'] = hashlib.sha256(config_path.read_bytes()).hexdigest()
    plan['started_unix_s'] = time.time()
    (out/'plan.json').write_text(json.dumps(plan, indent=2))
    records = []
    for repeat in range(plan['repetitions']):
        for target in plan['targets']:
            name = f'{repeat+1}-{target}'
            print('START '+name, flush=True)
            process = subprocess.Popen(['bash', 'scripts/run_python_baseline.sh', '--target', target],
                cwd=root, env=dict(os.environ, ROS_DOMAIN_ID='76'), start_new_session=True,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                output, _ = process.communicate(timeout=180)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    output, _ = process.communicate(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    output, _ = process.communicate()
            (out/(name+'.log')).write_text(output)
            record = dict(case=name, passed=False, exit_code=process.returncode)
            try:
                directory = [line.split('=', 1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')][-1]
                run = root/directory
                manifest = json.loads((run/'manifest.json').read_text())
                if manifest['controller_backend'] != 'baseline' or len(manifest['reference_paths']) != 1:
                    raise ValueError('requires single-path baseline')
                rows = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
                metrics = summarize(rows, manifest['reference_paths'][0], manifest['config'])
                audit = analyze(run)
                gates = plan['gates']
                checks = {key: metrics[key] is not None and metrics[key] <= limit
                          for key, limit in gates.items() if key != 'cruise_min_samples'}
                checks.update(cruise_coverage=metrics['cruise_samples'] >= gates['cruise_min_samples'],
                    execution=process.returncode == 0 and audit['status']['state'] == 'succeeded',
                    stopped=audit['stop_verified'], lateral=audit['lateral_rms_m'] <= .06 and audit['lateral_max_m'] <= .15,
                    timing=audit['timing']['control_round_trip_s']['max_s'] is not None and audit['timing']['control_round_trip_s']['max_s'] < .08,
                    source=manifest['source_sha256'] == plan['source_sha256'],
                    backend=all(manifest[k]['backend'] == 'python' for k in ('actuator_implementation', 'mpc_core_implementation', 'mpc_node_implementation')),
                    cleanup=not json.loads((Path(manifest['runtime_dir'])/'cleanup.json').read_text())['remaining_pids'])
                record.update(run_dir=directory, metrics=metrics, checks=checks, passed=all(checks.values()))
            except (ValueError, KeyError, IndexError, OSError) as error:
                record['error'] = str(error)
            records.append(record)
            (out/'results.json').write_text(json.dumps(records, indent=2))
            print(json.dumps(record), flush=True)
    result = dict(completed=len(records) == 6, passed=all(r['passed'] for r in records), results=records, plan=plan,
                  visual_verified=False, communication_issues_closed=False)
    (out/'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(dict(completed=result['completed'], passed=result['passed'])), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
