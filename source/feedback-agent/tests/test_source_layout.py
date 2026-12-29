import subprocess
import sys
import unittest


class SourceLayoutTests(unittest.TestCase):
    def test_domain_and_planning_are_independent_of_execution_and_ros(self):
        code = '''
import builtins
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name.startswith(('vehicle_execution', 'rclpy', 'feedback_agent.execution')):
        raise AssertionError(name)
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
from feedback_agent.domain.tasks import parse_task
from feedback_agent.planning.mission import decompose
from feedback_agent.planning.reference import ReferenceCatalog
from feedback_agent.planning.geometry import Grid, Vehicle, validate_candidate
assert len(decompose(parse_task('前往A然后B'))) == 2
'''
        result = subprocess.run([sys.executable, '-X', 'utf8', '-c', code], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_compatibility_imports_refer_to_same_implementations(self):
        from feedback_agent.core import run, parse_task
        from feedback_agent.decision.runtime import run as actual_run
        from feedback_agent.domain.tasks import parse_task as actual_parse
        from feedback_agent.environment import P1Adapter
        from feedback_agent.execution.p1 import P1Adapter as actual_adapter
        self.assertIs(run, actual_run)
        self.assertIs(parse_task, actual_parse)
        self.assertIs(P1Adapter, actual_adapter)
