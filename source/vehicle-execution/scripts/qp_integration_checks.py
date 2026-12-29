"""Real Gazebo checks for irregular references and an actual OSQP iteration-limit failure."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
from generate_test_routes import make_routes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', default='qp-integration-20261025')
    args = parser.parse_args()
    directory = root/'reports'/args.label
    directory.mkdir(parents=True, exist_ok=False)
    path = make_routes()['C']
    irregular = [path[i] for i in (0, 1, 2, 5, 9, 14, 20, 27, 35, 44, len(path)-1)]
    routes = directory/'irregular.json'
    routes.write_text(json.dumps(dict(frame_id='world', routes={'custom': irregular})))
    settings = directory/'iteration-limit.json'
    settings.write_text(json.dumps(dict(max_iterations=1)))
    checks = []
    cases = [('irregular', ['--routes', str(routes), '--target', 'custom',
                             '--xacro', 'wheelbase:=1.2', '--xacro', 'max_speed:=0.8'], 'succeeded'),
             ('solver_iteration_limit', ['--controller-config', str(settings)], 'failed')]
    for name, arguments, expected in cases:
        process = subprocess.Popen(['bash', str(root/'scripts/run_gazebo.sh'), '--controller', 'qp'] + arguments,
                                   cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        try:
            output, _ = process.communicate(timeout=210)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                output, _ = process.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                output, _ = process.communicate()
        (directory/(name+'.log')).write_text(output)
        runs = [line.split('=', 1)[1] for line in output.splitlines() if line.startswith('RUN_DIR=')]
        assert runs, output
        run = root/runs[-1]
        report = json.loads((run/'report.json').read_text())
        manifest = json.loads((run/'manifest.json').read_text())
        assert report['status']['state'] == expected and report['stop_verified'], report
        assert manifest['controller_backend'] == 'qp', manifest
        if name == 'solver_iteration_limit':
            assert process.returncode != 0 and report['status']['reason_code'] == 'SOLVER_FAILED'
            rows = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
            errors = [r['diagnostic'].get('controller_error', '') for r in rows]
            assert any('MAXIMUM_ITERATIONS_REACHED' in error for error in errors), errors
            assert manifest['controller_settings']['max_iterations'] == 1
        else:
            assert process.returncode == 0
            assert manifest['reference_paths'] == [json.loads(routes.read_text())['routes']['custom']]
            assert manifest['config']['wheelbase'] == 1.2 and manifest['config']['max_speed'] == 0.8
        checks.append(dict(case=name, passed=True, run_dir=runs[-1], report=report))
        (directory/'summary.json').write_text(json.dumps(checks, indent=2))
        print(json.dumps(checks[-1]), flush=True)


if __name__ == '__main__':
    main()
