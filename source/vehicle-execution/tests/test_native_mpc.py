import math
import os
from pathlib import Path
import unittest

LIBRARY=Path(__file__).resolve().parents[1]/'cpp/build/libvehicle_baseline_core.so'


@unittest.skipUnless(os.name=='posix' and LIBRARY.exists(),'Requires native MPC build')
class NativeMpcTests(unittest.TestCase):
    def test_extended_dynamic_requires_feedback_and_validates_settings(self):
        from vehicle_execution.control import State,Config
        from vehicle_execution.control.native import NativeBaseline
        settings=dict(reference_mode='arc_length',curve_heading_budget_rad=.1,steering_response_s=1.01,
            acceleration_profile='target_hold',steering_prediction='first_order')
        native=NativeBaseline(LIBRARY,settings)
        with self.assertRaisesRegex(ValueError,'MISSING_OR_INVALID_STEERING_FEEDBACK'):
            native(State(),[[0,0],[12,0]],0,Config(),desired_speed_mps=.8)
        result=native(State(),[[0,0],[12,0]],0,Config(),desired_speed_mps=.8,measured_steer=0)
        self.assertEqual(result[2]['desired_speed_source'],'task')
        self.assertEqual(result[2]['steering_prediction'],'first_order')
        with self.assertRaises(ValueError):NativeBaseline(LIBRARY,{'unknown':1})

    def test_extended_json_boundary_does_not_return_truncated_control(self):
        import ctypes
        from vehicle_execution.control.native import NativeBaseline
        native=NativeBaseline(LIBRARY)
        for payload in (b'{',b'[]'):
            buffer=ctypes.create_string_buffer(1024)
            self.assertEqual(native.library.ve_baseline_control_json(payload,len(payload),buffer,len(buffer)),1)
            self.assertIn(b'error',buffer.value)
        buffer=ctypes.create_string_buffer(2)
        self.assertEqual(native.library.ve_baseline_control_json(b'{}',2,buffer,2),3)

    def test_extreme_nonfinite_candidate_diagnostics_are_rejected(self):
        from vehicle_execution.control import State,Config
        from vehicle_execution.control.native import NativeBaseline
        with self.assertRaisesRegex(ValueError,'CPP_BASELINE_INVALID'):
            NativeBaseline(LIBRARY)(State(),[[0,0],[12,0]],0,Config(max_speed=1e300,max_accel=1e300))

    def test_abi_mismatch_is_rejected_without_fallback(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from vehicle_execution.control.native import NativeBaseline
        fake=SimpleNamespace(ve_baseline_abi_version=lambda:2)
        with patch('vehicle_execution.control.native.ctypes.CDLL',return_value=fake):
            with self.assertRaisesRegex(ValueError,'CPP_BASELINE_ABI_MISMATCH'):NativeBaseline(LIBRARY)

    def test_native_exception_status_is_an_error_not_a_zero_command(self):
        from types import SimpleNamespace
        from vehicle_execution.control import Config,State
        from vehicle_execution.control.native import NativeBaseline
        fake=NativeBaseline.__new__(NativeBaseline)
        fake.library=SimpleNamespace(ve_baseline_control=lambda *args:2)
        with self.assertRaisesRegex(ValueError,'CPP_BASELINE_INTERNAL_ERROR'):
            fake(State(),[[0,0],[2,0]],0,Config())

    def test_tie_breaking_and_invalid_state(self):
        from vehicle_execution.control import Config,State
        from vehicle_execution.control.native import NativeBaseline
        native=NativeBaseline(LIBRARY)
        self.assertEqual(native(State(),[[0,0]],0,Config())[:2],(-1.,0.))
        for state,path,previous in [(State(speed_mps=-.1),[[0,0]],0),(State(yaw_rad=math.nan),[[0,0]],0),
                                    (State(),[],0),(State(),[[0,0]],.8)]:
            with self.assertRaisesRegex(ValueError,'CPP_BASELINE_INVALID'):
                native(state,path,previous,Config())
