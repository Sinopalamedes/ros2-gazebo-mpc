#!/usr/bin/env bash
# Independent ASan/UBSan builds, no mutation of the actual runtime binaries.
set -eo pipefail
cd "$(dirname "$0")/.."
out="reports/cpp-sanitizers-20261026"
mkdir "$out"
cat > "$out/abi_fuzz.cpp" <<'CPP'
#include "vehicle_execution_runtime/baseline_api.h"
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>
int main() {
  std::mt19937 rng(2206);
  std::uniform_real_distribution<double> position(-10.,10.),unit(0.,1.);
  for (int i=0;i<250;++i) {
    const size_t count=1+rng()%2048;
    std::vector<double> path(2*count);
    for (double& point:path) point=position(rng);
    double state[]={position(rng),position(rng),position(rng),unit(rng)};
    double cfg[]={.1,1.,1.,1.,.5,.8},out[3]{};
    const double previous=unit(rng)-.5;
    if (ve_baseline_control(state,path.data(),count,previous,cfg,1+rng()%200,out)!=0)
      throw std::runtime_error("Unexpected valid-input rejection");
    if (!std::isfinite(out[2]) || std::abs(out[0])>1. || std::abs(out[1])>.5 || std::abs(out[1]-previous)>.08+1e-12)
      throw std::runtime_error("Output boundary failure");
  }
  std::cout << "250 fixed-seed bounded ABI cases passed\n";
}
CPP
flags=(-std=c++17 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all -Icpp/include)
g++ "${flags[@]}" cpp/tests/guard_core_test.cpp -o "$out/guard_test" > "$out/build-guard.log" 2>&1
g++ "${flags[@]}" cpp/src/baseline_core.cpp cpp/tests/baseline_core_test.cpp -o "$out/core_test" > "$out/build-core.log" 2>&1
g++ "${flags[@]}" cpp/src/baseline_core.cpp "$out/abi_fuzz.cpp" -o "$out/abi_fuzz" > "$out/build-fuzz.log" 2>&1
export ASAN_OPTIONS=detect_leaks=1
export UBSAN_OPTIONS=halt_on_error=1
"$out/guard_test" > "$out/guard.log" 2>&1
"$out/core_test" > "$out/core.log" 2>&1
"$out/abi_fuzz" > "$out/fuzz.log" 2>&1
printf '%s\n' '{"passed":true,"sanitizers":["address","undefined"],"bounded_abi_cases":250,"seed":2206,"scope":"Native pure tests, not ROS scheduling or real vehicle"}' > "$out/summary.json"
cat "$out/summary.json"
