"""Read-only startup prerequisites; never starts ROS, Gazebo or a vehicle."""
import hashlib
import importlib
import json
import os
from pathlib import Path
import platform
import shutil
import sys
from datetime import datetime, timezone


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DOMAIN = 121


def module_available(name):
    try:
        importlib.import_module(name)
    except (ImportError, OSError):
        return False
    return True


def inspect_environment(*, system=None, python_version=None, environ=None,
                        which=None, module_available=module_available):
    system = platform.system() if system is None else system
    python_version = sys.version_info[:2] if python_version is None else python_version
    environ = os.environ if environ is None else environ
    which = shutil.which if which is None else which
    checks = []

    def check(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

    check('platform', system == 'Linux', 'Run inside Linux/WSL with Jazzy sourced')
    check('python', tuple(python_version) >= (3, 11), 'Python >=3.11 required')
    check('ros_distro', environ.get('ROS_DISTRO') == 'jazzy', 'ROS_DISTRO must be jazzy')
    raw_domain = environ.get('ROS_DOMAIN_ID', str(DEFAULT_DOMAIN))
    try:
        domain = int(raw_domain)
        valid_domain = raw_domain.isascii() and raw_domain.isdecimal() and 0 <= domain <= 232
    except (ValueError, TypeError):
        domain, valid_domain = None, False
    check('ros_domain_id', valid_domain, 'Default 121; explicit integer override 0..232 allowed')
    for name in ('bash', 'ros2', 'gz', 'xacro', 'flock', 'setsid'):
        check('tool:' + name, which(name) is not None, 'Required executable on PATH')
    for name in ('rclpy', 'tf2_ros', 'gz.transport13', 'gz.msgs10'):
        check('module:' + name, module_available(name), 'Importable in this Python interpreter')
    files = []
    for folder in ('src', 'scripts', 'configs', 'description'):
        for path in sorted((ROOT / folder).rglob('*')):
            if path.is_file() and '__pycache__' not in path.parts:
                files.append({'path': path.relative_to(ROOT).as_posix(),
                              'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    return {
        'schema_version': 'project01-preflight/v1',
        'checked_at_utc': datetime.now(timezone.utc).isoformat(),
        'status': 'ready' if all(row['ok'] for row in checks) else 'blocked',
        'scope': 'startup prerequisites only; no simulation or stop verification',
        'environment': {'platform': system, 'python': '.'.join(map(str, python_version)),
                        'ros_distro': environ.get('ROS_DISTRO')},
        'ros_domain_id': domain if valid_domain else None,
        'source': {'algorithm': 'sha256', 'root': 'development/vehicle-execution',
                   'files': files},
        'checks': checks,
        'lifecycle': {'stop_verified': None, 'cleanup_verified': None,
                      'reason': 'No simulator or vehicle started'},
    }


def main():
    report = inspect_environment()
    print(json.dumps(report, ensure_ascii=True, indent=2))
    return 0 if report['status'] == 'ready' else 2


if __name__ == '__main__':
    raise SystemExit(main())
