import subprocess
import sys
import unittest


class MpcColdStartTests(unittest.TestCase):
    def test_curve_tracking_dependencies_are_loaded_before_deadline_callback(self):
        program='''
import builtins,sys
from vehicle_execution.control import Config,State,create_controller
controller=create_controller('baseline',dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=1.01))
original=builtins.__import__
def guarded(name,*args,**kwargs):
    if name=='speed_reference' and 'vehicle_execution.control.speed_reference' not in sys.modules:
        raise RuntimeError('file import inside deadline-bound controller')
    return original(name,*args,**kwargs)
builtins.__import__=guarded
controller(State(),[[0.,0.],[1.,0.],[2.,.1]],0.,Config())
'''
        result=subprocess.run([sys.executable,'-c',program],capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
