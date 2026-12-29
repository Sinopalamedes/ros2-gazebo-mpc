"""Real Gazebo smoke: externally generated custom route with Xacro overrides."""
import json
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
from dataclasses import asdict
from vehicle_execution.control import Config


def main():
    directory = root / 'reports/reference-custom-20261025'
    directory.mkdir(parents=True, exist_ok=False)
    config = directory / 'config.json'
    config.write_text(json.dumps(asdict(Config(wheelbase=1.2, max_speed=0.8))), encoding='utf-8')
    routes = directory / 'routes.json'
    subprocess.run([sys.executable, str(root / 'scripts/generate_test_routes.py'),
                    '--config', str(config), '--goal', '4', '1', '--point-id', 'demo',
                    '--output', str(routes)], cwd=root, check=True)
    result = subprocess.run(['bash', str(root / 'scripts/run_gazebo.sh'),
                             '--routes', str(routes), '--target', 'demo',
                             '--xacro', 'wheelbase:=1.2', '--xacro', 'max_speed:=0.8'],
                            cwd=root, capture_output=True, text=True, timeout=210)
    (directory / 'runner.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    result.check_returncode()
    run_dir = next(line.split('=', 1)[1] for line in result.stdout.splitlines() if line.startswith('RUN_DIR='))
    manifest = json.loads((root / run_dir / 'manifest.json').read_text())
    report = json.loads((root / run_dir / 'report.json').read_text())
    submitted = json.loads(routes.read_text())['routes']['demo']
    assert manifest['reference_paths'] == [submitted]
    assert manifest['config']['wheelbase'] == 1.2
    assert manifest['config']['max_speed'] == 0.8
    assert report['status']['state'] == 'succeeded' and report['stop_verified']
    summary = dict(passed=True, run_dir=run_dir, points=len(submitted), report=report)
    (directory / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
