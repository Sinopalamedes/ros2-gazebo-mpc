#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace vehicle_execution_runtime {
// Pure command boundary, independent of ROS/Gazebo and deterministic clock input.
struct Limits {
  double wheelbase, max_speed, max_steer;
  void validate() const {
    if (!std::isfinite(wheelbase) || !std::isfinite(max_speed) || !std::isfinite(max_steer) ||
        wheelbase <= 0 || max_speed <= 0 || max_steer <= 0 || max_steer >= std::acos(-1.0)/2)
      throw std::invalid_argument("INVALID_GUARD_CONFIG");
  }
  // Fields: linear.x, angular.z, linear.y, linear.z, angular.x, angular.y.
  bool accepts(const std::array<double,6>& command) const {
    for (double v : command) if (!std::isfinite(v)) return false;
    for (size_t i=2; i<command.size(); ++i) if (command[i] != 0) return false;
    return command[0] >= 0 && command[0] <= max_speed+1e-9 &&
           std::abs(command[1]) <= command[0]*std::tan(max_steer)/wheelbase+1e-9;
  }
};

struct Expiry {
  double last_command, timeout=0.25;
  bool expired=false;
  unsigned long accepted=0, invalid=0, timeouts=0;
  bool command(bool valid, double now) {
    if (!valid) { ++invalid; return false; }
    last_command=now; expired=false; ++accepted; return true;
  }
  bool check(double now) {
    if (now-last_command <= timeout) return false;
    if (!expired) ++timeouts;
    expired=true; return true;
  }
};
}  // namespace vehicle_execution_runtime
