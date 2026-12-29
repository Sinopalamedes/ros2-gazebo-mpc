#include "vehicle_execution_runtime/guard.hpp"
#include <limits>
#include <iostream>

void check(bool ok) { if (!ok) throw std::runtime_error("GUARD_TEST_FAILED"); }
int main() {
  using namespace vehicle_execution_runtime;
  Limits cfg{1.,1.,.5}; cfg.validate();
  check(cfg.accepts({.2,-.05,0,0,0,0}));
  check(!cfg.accepts({-.1,0,0,0,0,0}));
  check(!cfg.accepts({0,.01,0,0,0,0}));
  check(!cfg.accepts({.2,1,0,0,0,0}));
  check(!cfg.accepts({.2,0,0,0,0,std::numeric_limits<double>::infinity()}));
  check(!cfg.accepts({std::numeric_limits<double>::quiet_NaN(),0,0,0,0,0}));
  Expiry state{0.};
  check(!state.check(.25)); check(state.check(.251)); check(state.check(.3)); check(state.timeouts==1);
  check(!state.command(false,.31));check(state.last_command==0);check(state.invalid==1);
  check(state.command(true,.32));check(!state.expired);check(!state.check(.5));
  check(state.check(.6));check(state.timeouts==2);check(state.accepted==1);
  bool rejected=false;try { Limits{0,1,.5}.validate(); } catch(const std::invalid_argument&) { rejected=true; }
  check(rejected);
  std::cout << "bounds, nonfinite, expiry, recovery, invalid freshness: passed\n";
}
