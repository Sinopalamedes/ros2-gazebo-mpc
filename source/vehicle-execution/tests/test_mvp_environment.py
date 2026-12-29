import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'scripts/check_mvp_environment.py'
spec = importlib.util.spec_from_file_location('check_mvp_environment', SCRIPT)
preflight = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preflight)


class MVPEnvironmentTests(unittest.TestCase):
    def inspect(self, **kwargs):
        values = dict(system='Linux', python_version=(3, 11),
                      environ={'ROS_DISTRO': 'jazzy'},
                      which=lambda name: '/usr/bin/' + name,
                      module_available=lambda name: True)
        values.update(kwargs)
        return preflight.inspect_environment(**values)

    def test_ready_is_only_preflight_and_source_has_hashes(self):
        result = self.inspect()
        self.assertEqual(result['status'], 'ready')
        self.assertIsNone(result['lifecycle']['stop_verified'])
        self.assertEqual(result['ros_domain_id'], 121)
        self.assertTrue(result['source']['files'])
        self.assertTrue(all(len(row['sha256']) == 64 for row in result['source']['files']))

    def test_missing_tools_and_modules_block(self):
        result = self.inspect(which=lambda name: None, module_available=lambda name: False)
        self.assertEqual(result['status'], 'blocked')
        failed = {row['name'] for row in result['checks'] if not row['ok']}
        self.assertIn('tool:gz', failed)
        self.assertIn('module:rclpy', failed)

    def test_platform_python_and_distribution_are_checked(self):
        for kwargs, check in [({'system': 'Windows'}, 'platform'),
                              ({'python_version': (3, 10)}, 'python'),
                              ({'environ': {'ROS_DISTRO': 'humble'}}, 'ros_distro')]:
            with self.subTest(check=check):
                result = self.inspect(**kwargs)
                self.assertFalse(next(row['ok'] for row in result['checks'] if row['name'] == check))

    def test_domain_validation_and_explicit_override(self):
        for domain in ('-1', '233', 'abc', ''):
            with self.subTest(domain=domain):
                self.assertEqual(self.inspect(environ={'ROS_DISTRO': 'jazzy', 'ROS_DOMAIN_ID': domain})['status'], 'blocked')
        self.assertEqual(self.inspect(environ={'ROS_DISTRO': 'jazzy', 'ROS_DOMAIN_ID': '122'})['ros_domain_id'], 122)

    def test_project_reservation_and_launcher_default_match(self):
        isolation = json.loads((ROOT.parents[1] / 'environment/isolation.json').read_text(encoding='utf-8'))
        domain = isolation['ros_domain_id_reserved']
        self.assertEqual(preflight.DEFAULT_DOMAIN, domain)
        self.assertIn('${ROS_DOMAIN_ID:-' + str(domain) + '}', (ROOT / 'scripts/run_gazebo.sh').read_text(encoding='utf-8'))

    def test_cli_outputs_json_and_exit_status_without_starting_simulator(self):
        result = subprocess.run([sys.executable, str(SCRIPT)], capture_output=True, text=True, timeout=15)
        report = json.loads(result.stdout)
        self.assertEqual(result.returncode, 0 if report['status'] == 'ready' else 2)
        self.assertEqual(report['schema_version'], 'project01-preflight/v1')


if __name__ == '__main__':
    unittest.main()
