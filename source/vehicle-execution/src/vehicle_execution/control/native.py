"""Explicit native finite-candidate core adapter; ROS supervision stays unchanged."""
import ctypes
from pathlib import Path
import time
import json
import math
from dataclasses import asdict


class NativeBaseline:
    supports_desired_speed = True
    def __init__(self, library, settings=None):
        from . import create_controller
        self.settings=dict(settings or {})
        validated=create_controller('baseline',self.settings)
        self.requires_measured_steer=getattr(validated,'requires_measured_steer',False)
        self.library_path = str(Path(library).resolve(strict=True))
        self.library = ctypes.CDLL(self.library_path)
        self.library.ve_baseline_abi_version.restype = ctypes.c_int
        if self.library.ve_baseline_abi_version() != 1:
            raise ValueError('CPP_BASELINE_ABI_MISMATCH')
        pointer = ctypes.POINTER(ctypes.c_double)
        self.library.ve_baseline_control.argtypes = [pointer,pointer,ctypes.c_size_t,ctypes.c_double,pointer,ctypes.c_int,pointer]
        self.library.ve_baseline_control.restype = ctypes.c_int
        self.extended=hasattr(self.library,'ve_baseline_extended_version')
        if self.extended:
            self.library.ve_baseline_extended_version.restype=ctypes.c_int
            if self.library.ve_baseline_extended_version()!=1:raise ValueError('CPP_BASELINE_EXTENSION_MISMATCH')
            self.library.ve_baseline_control_json.argtypes=[ctypes.c_char_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t]
            self.library.ve_baseline_control_json.restype=ctypes.c_int
        elif self.settings:raise ValueError('CPP_BASELINE_EXTENSION_NOT_AVAILABLE')
        self.supports_desired_speed=self.extended

    def __call__(self, state, path, previous_steer, cfg, *, desired_speed_mps=None, measured_steer=None):
        started = time.perf_counter()
        if getattr(self,'extended',False):
            from vehicle_execution.control_contract import validate_desired_speed
            validate_desired_speed(desired_speed_mps)
            if self.requires_measured_steer and (measured_steer is None or isinstance(measured_steer,bool)
                    or not math.isfinite(measured_steer) or abs(measured_steer)>.7):
                raise ValueError('MISSING_OR_INVALID_STEERING_FEEDBACK')
            request=dict(request_id='native-core',stamp=1,state=asdict(state),path=path,previous_steer=previous_steer,
                config=asdict(cfg),expires_monotonic_s=1.,settings=self.settings)
            if desired_speed_mps is not None:request['desired_speed_mps']=desired_speed_mps
            if measured_steer is not None:request['measured_steer']=measured_steer
            try:payload=json.dumps(request,allow_nan=False).encode()
            except ValueError as error:raise ValueError('CPP_BASELINE_INVALID_INPUT_OR_RESULT') from error
            buffer=ctypes.create_string_buffer(65536)
            status=self.library.ve_baseline_control_json(payload,len(payload),buffer,len(buffer))
            if status in (2,3):raise ValueError('CPP_BASELINE_INTERNAL_ERROR' if status==2 else 'CPP_BASELINE_OUTPUT_TOO_LARGE')
            result=json.loads(buffer.value)
            if status:raise ValueError('CPP_BASELINE_INVALID_INPUT_OR_RESULT: '+result.get('error','unknown'))
            diagnostic=result['diagnostic'];diagnostic.update(solve_duration_s=time.perf_counter()-started,
                computation_backend='cpp',native_abi_version=1,native_extension_version=1)
            return result['acceleration'],result['steer'],diagnostic
        if desired_speed_mps is not None or measured_steer is not None:
            raise ValueError('CPP_BASELINE_EXTENSION_NOT_AVAILABLE')
        state_array = (ctypes.c_double*4)(state.x_m,state.y_m,state.yaw_rad,state.speed_mps)
        xy = (ctypes.c_double*(2*len(path)))(*(value for point in path for value in point))
        config = (ctypes.c_double*6)(cfg.dt,cfg.wheelbase,cfg.max_speed,cfg.max_accel,cfg.max_steer,cfg.steer_rate)
        result = (ctypes.c_double*3)()
        status = self.library.ve_baseline_control(state_array,xy,len(path),previous_steer,config,cfg.horizon,result)
        if status == 2:
            raise ValueError('CPP_BASELINE_INTERNAL_ERROR')
        if status:
            raise ValueError('CPP_BASELINE_INVALID_INPUT_OR_RESULT')
        return result[0],result[1],dict(solver_status='finite_candidates_optimal',cost=result[2],
            solve_duration_s=time.perf_counter()-started,computation_backend='cpp',native_abi_version=1)
