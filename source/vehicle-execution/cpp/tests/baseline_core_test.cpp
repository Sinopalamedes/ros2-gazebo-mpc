#include "vehicle_execution_runtime/baseline_api.h"
#include <stdexcept>
#include <limits>

void check(bool ok) {if (!ok) throw std::runtime_error("BASELINE_CORE_TEST_FAILED");}
int main() {
  double state[]={0,0,0,0},path[]={0,0,3,0},cfg[]={.1,1,1,1,.5,.8},out[3]{};
  check(ve_baseline_abi_version()==1);
  check(ve_baseline_control(state,path,2,0,cfg,15,out)==0);
  check(out[0]==1 && out[1]==0);
  check(ve_baseline_control(state,path,1,0,cfg,15,out)==0);
  check(out[0]==-1 && out[1]==0); // Same-cost candidates use acceleration as tie breaker.
  check(ve_baseline_control(state,path,0,0,cfg,15,out)!=0);
  check(ve_baseline_control(state,path,2,0,cfg,201,out)!=0);
  check(ve_baseline_control(state,path,2,.8,cfg,15,out)!=0);
  state[3]=std::numeric_limits<double>::quiet_NaN();
  check(ve_baseline_control(state,path,2,0,cfg,15,out)!=0);
}
