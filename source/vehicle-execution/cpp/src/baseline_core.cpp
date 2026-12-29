// Exact finite-candidate algorithm migration, not a new optimization formulation.
#include "vehicle_execution_runtime/baseline_api.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <tuple>
#include <limits>
#include "vehicle_execution_runtime/baseline_extended.hpp"
#include <cstring>

namespace {
using State=std::array<double,4>;
State advance(const State& state,double acceleration,double steer,const double* cfg) {
  const double speed=std::clamp(state[3]+acceleration*cfg[0],0.,cfg[2]);
  const double average=(state[3]+speed)/2;
  const double yaw_delta=average*std::tan(steer)/cfg[1]*cfg[0];
  return {state[0]+average*std::cos(state[2]+yaw_delta/2)*cfg[0],
          state[1]+average*std::sin(state[2]+yaw_delta/2)*cfg[0],state[2]+yaw_delta,speed};
}
double distance(const State& state,const double* point) {return std::hypot(state[0]-point[0],state[1]-point[1]);}
// Python round uses ties-to-even; std::round would change reference indices at .5.
double round_even(double value) {
  double low=std::floor(value), fraction=value-low;
  if (fraction<.5) return low;
  if (fraction>.5) return low+1;
  return std::fmod(low,2)==0?low:low+1;
}
}

extern "C" int ve_baseline_abi_version(void) { return 1; }
static int solve_control(const double* input,const double* xy,size_t points,double previous,
                                   const double* cfg,int horizon,double* output) {
  if (!input || !xy || !cfg || !output || points<1 || points>2048 || horizon<1 || horizon>200) return 1;
  for (size_t i=0;i<4;++i) if (!std::isfinite(input[i])) return 1;
  for (size_t i=0;i<6;++i) if (!std::isfinite(cfg[i]) || cfg[i]<=0) return 1;
  if (cfg[0]>1 || cfg[4]>=std::acos(-1.)/2 || input[3]<0 || !std::isfinite(previous) || std::abs(previous)>cfg[4]+1e-9) return 1;
  for (size_t i=0;i<2*points;++i) if (!std::isfinite(xy[i]) || std::abs(xy[i])>1e6) return 1;
  State state{input[0],input[1],input[2],input[3]};
  size_t nearest=0;
  for (size_t i=1;i<points;++i) if (distance(state,xy+2*i)<distance(state,xy+2*nearest)) nearest=i;
  const double remaining=distance(state,xy+2*(points-1));
  const double target=std::min(cfg[2],std::sqrt(2*cfg[3]*std::max(0.,remaining-.08)));
  const double limit=cfg[5]*cfg[0];
  std::set<double> steering;
  for (int i=-2;i<=2;++i) steering.insert(std::clamp(previous+limit*i/2,-cfg[4],cfg[4]));
  auto best=std::make_tuple(std::numeric_limits<double>::infinity(),0.,0.);
  bool selected=false;
  for (double delta:steering) {
    for (double acceleration:{-cfg[3],0.,cfg[3]}) {
      State predicted=state;double cost=0.;
      for (int step=0;step<horizon;++step) {
        predicted=advance(predicted,acceleration,delta,cfg);
        const double progress=(step+1)*std::max(state[3],.3)*cfg[0]/.1;
        // Saturate before integer conversion, including extremely large finite speeds.
        const size_t index=progress>=static_cast<double>(points)?points-1:
          std::min(points-1,nearest+static_cast<size_t>(std::max(1.,round_even(progress))));
        const double gap=distance(predicted,xy+2*index),speed_error=predicted[3]-target;
        cost+=5*gap*gap+speed_error*speed_error;
      }
      cost+=.05*delta*delta;
      const auto candidate=std::make_tuple(cost,acceleration,delta);
      if (!selected || candidate<best) {best=candidate;selected=true;}
    }
  }
  if (!selected || !std::isfinite(std::get<0>(best))) return 1;
  output[0]=std::get<1>(best);output[1]=std::get<2>(best);output[2]=std::get<0>(best);
  return 0;
}

extern "C" int ve_baseline_control(const double* input,const double* xy,size_t points,double previous,
                                   const double* cfg,int horizon,double* output) {
  try { return solve_control(input,xy,points,previous,cfg,horizon,output); }
  catch (...) { return 2; }  // Never unwind C++ exceptions across the foreign-function boundary.
}

namespace vehicle_execution_runtime {
Json baseline_solve(const MpcRequest& request,const BaselineSettings& settings) {
  return baseline_solve_inline(request,settings);
}
}
extern "C" int ve_baseline_extended_version() {return 1;}
extern "C" int ve_baseline_control_json(const char* input,size_t size,char* output,size_t capacity) {
  if (!input || !output || size<1 || size>1000000 || capacity<2) return 1;
  try {
  nlohmann::json result;int status=0;
  try {
    auto value=nlohmann::json::parse(input,input+size);
    auto settings=vehicle_execution_runtime::baseline_settings(value.value("settings",nlohmann::json::object()));
    result=vehicle_execution_runtime::baseline_solve(vehicle_execution_runtime::parse_request(value),settings);
  } catch (const std::exception& error) {result={{"error",error.what()}};status=1;}
    catch (...) {result={{"error","CPP_BASELINE_INTERNAL_ERROR"}};status=2;}
  try {
    std::string text=result.dump();if (text.size()+1>capacity) return 3;
    std::memcpy(output,text.c_str(),text.size()+1);return status;
  } catch (...) {return 2;}
  } catch (...) {return 2;} // Includes allocation failures while constructing an error reply.
}
