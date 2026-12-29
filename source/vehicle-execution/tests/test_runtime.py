import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest
import uuid


@unittest.skipUnless(os.name == 'posix' and Path('/proc').exists(), 'Linux process ownership test')
class RuntimeTests(unittest.TestCase):
    def test_cleanup_escalates_and_does_not_touch_other_launch(self):
        script = Path(__file__).resolve().parents[1] / 'scripts/cleanup_runtime.py'
        spec = importlib.util.spec_from_file_location('cleanup_runtime', script)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        processes = []
        identities = ['launch-' + uuid.uuid4().hex for _ in range(2)]
        code = ('import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); '
                'signal.signal(signal.SIGTERM,signal.SIG_IGN); print("READY",flush=True); time.sleep(60)')
        try:
            for identity in identities:
                env = dict(os.environ, VEHICLE_LAUNCH_ID=identity)
                process = subprocess.Popen([sys.executable, '-c', code], env=env, stdout=subprocess.PIPE, text=True)
                processes.append(process)
                self.assertEqual(process.stdout.readline().strip(), 'READY')
            started = time.monotonic()
            self.assertEqual(module.cleanup(identities[0], {os.getpid(), os.getppid()}), [])
            elapsed = time.monotonic() - started
            self.assertLess(elapsed, 8.0)
            self.assertLess(processes[0].wait(timeout=1), 0)
            self.assertIsNone(processes[1].poll())
        finally:
            for process in processes:
                if process.poll() is None:
                    process.kill()
                process.wait(timeout=2)
                process.stdout.close()
