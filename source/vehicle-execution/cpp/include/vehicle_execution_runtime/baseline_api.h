#pragma once
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
// ABI 1: flat doubles avoid compiler-specific struct layout across Python/C++.
// state=[x,y,yaw,v], xy=[x0,y0,...], config=[dt,L,max_v,max_a,max_delta,delta_rate].
// output=[acceleration,target_delta,cost]. 0=success, 1=invalid input/nonfinite result,
// 2=internal native exception. No C++ exception escapes this C ABI.
int ve_baseline_abi_version(void);
int ve_baseline_control(const double* state,const double* xy,size_t points,double previous_delta,
                        const double* config,int horizon,double* output);
// Additive extension; ABI 1 remains available. Bounded JSON input/output includes
// settings, optional task speed/actual steer and full algorithm diagnostics.
int ve_baseline_extended_version(void);
int ve_baseline_control_json(const char* input,size_t input_size,char* output,size_t output_capacity);
#ifdef __cplusplus
}
#endif
