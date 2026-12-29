#pragma once
// Port of the frozen Python finite-candidate controller. No new tuning/model.
#include "vehicle_execution_runtime/mpc_request.hpp"
#include <tuple>

namespace vehicle_execution_runtime {
struct BaselineSettings {
  std::string reference="legacy_index", acceleration="constant", steering="instant", curve_profile="window";
  bool curve=false;
  double heading=0, response=0;
};
inline BaselineSettings baseline_settings(const Json& j) {
  BaselineSettings s;
  try {
    if (j.is_null()) return s;
    if (!j.is_object()) throw std::invalid_argument("object");
    if (j.empty()) return s;
    const std::set<std::string> allowed={"reference_mode","acceleration_profile","steering_prediction",
      "curve_heading_budget_rad","steering_response_s","curve_speed_profile"};
    for (auto it=j.begin();it!=j.end();++it) if (!allowed.count(it.key())) throw std::invalid_argument("key");
    s.reference=j.at("reference_mode").get<std::string>();
    s.acceleration=j.value("acceleration_profile",std::string("constant"));
    s.steering=j.value("steering_prediction",std::string("instant"));
    s.curve_profile=j.value("curve_speed_profile",std::string("window"));
    if (s.reference!="legacy_index" && s.reference!="arc_length") throw std::invalid_argument("reference");
    if (s.acceleration!="constant" && s.acceleration!="target_hold") throw std::invalid_argument("acceleration");
    if (s.steering!="instant" && s.steering!="first_order") throw std::invalid_argument("steering");
    if (s.curve_profile!="window" && s.curve_profile!="braking_envelope") throw std::invalid_argument("curve profile");
    s.curve=j.contains("curve_heading_budget_rad") || j.contains("steering_response_s");
    if (s.curve) {
      if (!number(j.at("curve_heading_budget_rad")) || !number(j.at("steering_response_s"))) throw std::invalid_argument("curve");
      s.heading=j.at("curve_heading_budget_rad").get<double>();s.response=j.at("steering_response_s").get<double>();
      if (s.heading<=0 || s.heading>=std::acos(-1.)/2 || s.response<=0 || s.reference!="arc_length") throw std::invalid_argument("curve");
    }
    if ((s.acceleration=="target_hold" && s.reference!="arc_length") ||
        (s.steering=="first_order" && (!s.curve || s.reference!="arc_length")) ||
        (j.contains("curve_speed_profile") && !s.curve)) throw std::invalid_argument("paired settings");
    return s;
  } catch (const std::exception&) {throw std::invalid_argument("INVALID_ARGUMENT: baseline reference settings");}
}
using BaselinePoint=std::array<double,2>;
using BaselineState=std::array<double,4>;
inline double baseline_gap(const BaselinePoint& a,const BaselinePoint& b) {return std::hypot(a[0]-b[0],a[1]-b[1]);}
inline double baseline_station(double x,double y,const std::vector<BaselinePoint>& path) {
  double station=0,best_station=0,best_gap=std::numeric_limits<double>::infinity();bool found=false;
  for (size_t i=0;i+1<path.size();++i) {
    const auto& a=path[i];const auto& b=path[i+1];double dx=b[0]-a[0],dy=b[1]-a[1],squared=dx*dx+dy*dy;
    if (squared<=0) continue;
    double ratio=std::clamp(((x-a[0])*dx+(y-a[1])*dy)/squared,0.,1.);
    double gap=std::hypot(x-a[0]-ratio*dx,y-a[1]-ratio*dy);
    if (!found || gap<best_gap) {best_gap=gap;best_station=station+ratio*std::sqrt(squared);found=true;}
    station+=std::sqrt(squared);
  }
  if (!found) throw std::invalid_argument("INVALID_ARGUMENT: path has no segment");
  return best_station;
}
inline BaselineState baseline_advance(const BaselineState& z,double a,double delta,const std::array<double,6>& c) {
  double v=std::min(c[2],std::max(0.,z[3]+a*c[0])),average=(z[3]+v)/2;
  double yaw_delta=average*std::tan(delta)/c[1]*c[0];
  return {z[0]+average*std::cos(z[2]+yaw_delta/2)*c[0],z[1]+average*std::sin(z[2]+yaw_delta/2)*c[0],z[2]+yaw_delta,v};
}
inline double baseline_round_even(double value) {
  double low=std::floor(value),f=value-low;
  return f<.5?low:f>.5?low+1:(std::fmod(low,2.)==0?low:low+1);
}
inline Json baseline_solve_inline(const MpcRequest& r,const BaselineSettings& s) {
  const auto& c=r.model;const auto& z=r.state;std::vector<BaselinePoint> path;
  for (size_t i=0;i<r.path.size();i+=2) path.push_back({r.path[i],r.path[i+1]});
  bool explicit_speed=r.original.contains("desired_speed_mps") && !r.original["desired_speed_mps"].is_null();
  double requested=explicit_speed?r.original["desired_speed_mps"].get<double>():c[2];
  double measured=0;
  if (s.steering=="first_order") {
    if (!r.original.contains("measured_steer") || !number(r.original["measured_steer"]) ||
        std::abs(r.original["measured_steer"].get<double>())>.7) throw std::invalid_argument("MISSING_OR_INVALID_STEERING_FEEDBACK");
    measured=r.original["measured_steer"].get<double>();
  }
  size_t nearest=0;
  for (size_t i=1;i<path.size();++i) if (std::hypot(z[0]-path[i][0],z[1]-path[i][1])<std::hypot(z[0]-path[nearest][0],z[1]-path[nearest][1])) nearest=i;
  double remaining=std::hypot(z[0]-path.back()[0],z[1]-path.back()[1]);
  double braking=std::sqrt(2*c[3]*std::max(0.,remaining-.08));
  double target=std::min({c[2],braking,requested});
  std::vector<std::pair<std::string,double>> limits={{"global_limit",c[2]},{"goal_braking",braking}};
  if (explicit_speed) limits.push_back({"desired_speed",requested});
  Json diagnostic=Json::object();
  if (s.curve) {
    std::vector<BaselinePoint> points;
    for (const auto& p:path) if (points.empty() || baseline_gap(points.back(),p)>1e-9) points.push_back(p);
    if (points.size()<2) throw std::invalid_argument("INVALID_ARGUMENT: nonzero path required");
    std::vector<double> stations={0.};
    for (size_t i=1;i<points.size();++i) stations.push_back(stations.back()+baseline_gap(points[i-1],points[i]));
    double station=baseline_station(z[0],z[1],points),lookahead=c[2]*s.response+c[2]*c[2]/(2*c[3]);
    double maximum=0,envelope=c[2];
    for (size_t i=1;i+1<points.size();++i) {
      if (stations[i+1]<station) continue;
      if (s.curve_profile=="window" && stations[i-1]>station+lookahead) continue;
      const auto& a=points[i-1];const auto& b=points[i];const auto& p=points[i+1];
      double denominator=baseline_gap(a,b)*baseline_gap(b,p)*baseline_gap(p,a);
      if (denominator<=1e-15) throw std::invalid_argument("INVALID_ARGUMENT: degenerate curvature");
      double cross=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]);
      double curvature=2*std::abs(cross)/denominator;
      if (stations[i-1]<=station+lookahead) maximum=std::max(maximum,curvature);
      if (s.curve_profile=="braking_envelope" && curvature>=1e-9) {
        double local=std::min(c[2],s.heading/(s.response*curvature)),available=std::max(0.,stations[i-1]-station-lookahead);
        envelope=std::min(envelope,std::sqrt(local*local+2*c[3]*available));
      }
    }
    double window=maximum<1e-9?c[2]:std::min(c[2],s.heading/(s.response*maximum));
    double cap=s.curve_profile=="braking_envelope"?std::min(window,envelope):window;
    target=std::min(target,cap);limits.push_back({"curve_response",cap});
    diagnostic={{"curve_curvature_inv_m",maximum},{"curve_speed_limit_mps",cap},{"curve_speed_profile",s.curve_profile},
      {"curve_window_limit_mps",window},{"curve_heading_budget_rad",s.heading},{"steering_response_s",s.response},{"curve_lookahead_m",lookahead}};
  }
  std::vector<BaselinePoint> references;
  if (s.reference=="arc_length") {
    std::vector<double> stations={0.};
    for (size_t i=1;i<path.size();++i) stations.push_back(stations.back()+baseline_gap(path[i-1],path[i]));
    if (stations.back()<=0) throw std::invalid_argument("INVALID_ARGUMENT: nonzero path required");
    double station=baseline_station(z[0],z[1],path),speed=z[3];
    for (int step=0;step<r.horizon;++step) {
      double next=std::max(speed-c[3]*c[0],std::min(speed+c[3]*c[0],target));
      station=std::min(stations.back(),station+(speed+next)*c[0]/2);
      size_t index=std::min(path.size()-2,static_cast<size_t>(std::upper_bound(stations.begin(),stations.end(),station)-stations.begin()-1));
      while (index>0 && stations[index+1]==stations[index]) --index;
      double ratio=(station-stations[index])/(stations[index+1]-stations[index]);
      references.push_back({path[index][0]+ratio*(path[index+1][0]-path[index][0]),path[index][1]+ratio*(path[index+1][1]-path[index][1])});speed=next;
    }
  }
  std::set<double> steering,accelerations={-c[3],0.,c[3]};
  for (int i=-2;i<=2;++i) steering.insert(std::clamp(r.previous+c[5]*c[0]*i/2,-c[4],c[4]));
  if (s.curve || explicit_speed) accelerations.insert(std::clamp((target-z[3])/(r.horizon*c[0]),-c[3],c[3]));
  std::tuple<double,double,double> best;bool selected=false;Json candidates=Json::array();
  for (double delta:steering) for (double acceleration:accelerations) {
    auto predicted=z;double predicted_steer=measured,first=acceleration,position_cost=0,speed_cost=0,cost=0;
    bool approaching=acceleration*(target-z[3])>0;Json reached=nullptr;
    for (int step=0;step<r.horizon;++step) {
      double a=acceleration;
      if (s.acceleration=="target_hold" && approaching) {
        double needed=(target-predicted[3])/c[0];
        a=acceleration>0?std::max(0.,std::min(acceleration,needed)):std::min(0.,std::max(acceleration,needed));
        if (std::abs(a)<std::abs(acceleration) && reached.is_null()) reached=step;
      }
      if (step==0) first=a;
      if (s.steering=="first_order") {
        double next=predicted_steer+(delta-predicted_steer)*(-std::expm1(-c[0]/s.response));
        predicted=baseline_advance(predicted,a,(predicted_steer+next)/2,c);predicted_steer=next;
      } else predicted=baseline_advance(predicted,a,delta,c);
      double progress=(step+1)*std::max(z[3],.3)*c[0]/.1;
      size_t index=progress>=static_cast<double>(path.size())?path.size()-1:
        std::min(path.size()-1,nearest+static_cast<size_t>(std::max(1.,baseline_round_even(progress))));
      const auto& reference=s.reference=="arc_length"?references[step]:path[index];
      double gap=std::hypot(predicted[0]-reference[0],predicted[1]-reference[1]),error=predicted[3]-target;
      position_cost+=5*(gap*gap);speed_cost+=error*error;cost+=5*(gap*gap)+error*error;
    }
    cost+=.05*(delta*delta);auto candidate=std::make_tuple(cost,first,delta);
    if (!std::isfinite(cost) || !std::isfinite(position_cost) || !std::isfinite(speed_cost))
      throw std::invalid_argument("CPP_BASELINE_INVALID_INPUT_OR_RESULT");
    candidates.push_back({{"acceleration_mps2",first},{"candidate_acceleration_mps2",acceleration},{"steer_rad",delta},
      {"target_reached_step",reached},{"position_cost",position_cost},{"speed_cost",speed_cost},{"total_cost",cost}});
    if (!selected || candidate<best) {selected=true;best=candidate;}
  }
  if (!selected || !std::isfinite(std::get<0>(best))) throw std::invalid_argument("CPP_BASELINE_INVALID_INPUT_OR_RESULT");
  Json reasons=Json::array();for (const auto& item:limits) if (std::abs(item.second-target)<=1e-8) reasons.push_back(item.first);
  diagnostic.update(Json{{"solver_status","finite_candidates_optimal"},{"cost",std::get<0>(best)},
    {"target_speed_mps",target},{"reference_mode",s.reference},{"acceleration_profile",s.acceleration},{"steering_prediction",s.steering},
    {"prediction_initial_steer_rad",s.steering=="first_order"?measured:r.previous},{"desired_speed_mps",requested},
    {"global_speed_limit_mps",c[2]},{"desired_speed_source",explicit_speed?"task":"legacy_max_speed"},
    {"speed_limit_reasons",reasons},{"algorithm_acceleration_mps2",std::get<1>(best)},{"candidate_costs",candidates}});
  return {{"acceleration",std::get<1>(best)},{"steer",std::get<2>(best)},{"diagnostic",diagnostic}};
}
// Implemented by the shared library: the ROS node must execute the real core.
Json baseline_solve(const MpcRequest& request,const BaselineSettings& settings);
} // namespace vehicle_execution_runtime
