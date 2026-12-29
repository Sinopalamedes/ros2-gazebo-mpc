import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch
from vehicle_execution.execution.carla_lease import control_lease,ControlSourceBusy


class LeaseTests(unittest.TestCase):
    def test_other_process_cannot_acquire_kernel_lock(self):
        import subprocess
        import sys
        with tempfile.TemporaryDirectory() as folder,patch('vehicle_execution.execution.carla_lease.LEASE_PATH',Path(folder)/'control.lock'):
            path=Path(folder)/'control.lock'
            code="from pathlib import Path\nfrom vehicle_execution.execution import carla_lease as m\nm.LEASE_PATH=Path("+repr(str(path))+')\ntry:\n with m.control_lease(): print("acquired")\nexcept m.ControlSourceBusy: print("busy")'
            with control_lease():
                result=subprocess.run([sys.executable,'-c',code],capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertEqual(result.stdout.strip(),'busy')
    def test_nested_same_thread_and_release(self):
        with tempfile.TemporaryDirectory() as folder,patch('vehicle_execution.execution.carla_lease.LEASE_PATH',Path(folder)/'control.lock'):
            with control_lease():
                with control_lease():pass
            with control_lease():pass

    def test_other_thread_rejected_and_exception_releases(self):
        observed=[]
        with tempfile.TemporaryDirectory() as folder,patch('vehicle_execution.execution.carla_lease.LEASE_PATH',Path(folder)/'control.lock'):
            def attempt():
                try:
                    with control_lease():observed.append('acquired')
                except ControlSourceBusy:observed.append('busy')
            with control_lease():
                thread=threading.Thread(target=attempt);thread.start();thread.join()
            self.assertEqual(observed,['busy'])
            with self.assertRaises(RuntimeError):
                with control_lease():raise RuntimeError('test')
            with control_lease():pass
