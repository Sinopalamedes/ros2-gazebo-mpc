import os
from pathlib import Path
import subprocess
import unittest


@unittest.skipUnless(os.name=='posix','Requires Bash launcher')
class BaselineLauncherTests(unittest.TestCase):
    def test_rejects_backend_override_and_unknown_route_before_launch(self):
        root=Path(__file__).resolve().parents[1]
        for arguments in (['--controller','qp'],['--target','D'],['--target']):
            with self.subTest(arguments=arguments):
                result=subprocess.run(['bash','scripts/run_python_baseline.sh']+arguments,cwd=root,capture_output=True,text=True,timeout=5)
                self.assertEqual(result.returncode,2)
                self.assertNotIn('RUN_DIR=',result.stdout)
