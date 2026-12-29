#pragma once
// Internal JSON request contract for the optional native ROS service.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace vehicle_execution_runtime {
using Json=nlohmann::json;
inline bool number(const Json& value) {
  return value.is_number() && std::isfinite(value.get<double>());
}
inline size_t codepoints(const std::string& value) {
  size_t count=0;
  for (unsigned char c:value) if ((c&0xc0)!=0x80) ++count;
  return count;
}
struct MpcRequest {
  Json original,config;
  std::string id;
  std::int64_t stamp;
  std::array<double,4> state;
  std::array<double,6> model;
  std::vector<double> path;
  double previous,expires;
  int horizon;
  double budget() const {return std::min(.2,model[0]*.8);}
};

inline MpcRequest parse_request(const Json& request) {
  try {
    if (!request.is_object() || !request.at("request_id").is_string()) throw std::invalid_argument("identity");
    const auto id=request.at("request_id").get<std::string>();
    if (codepoints(id)<1 || codepoints(id)>128) throw std::invalid_argument("identity");
    const auto stamp=request.at("stamp");
    if (!stamp.is_number_integer() || stamp<=0 || stamp>=Json(std::uint64_t(1)<<63)) throw std::invalid_argument("stamp");
    Json cfg={{"dt",.1},{"wheelbase",1.},{"max_steer",.5},{"steer_rate",.8},{"max_accel",1.},{"max_speed",1.},
              {"position_tolerance",.2},{"stop_speed",.05},{"dwell",.5},{"timeout",60.},{"no_progress",8.},
              {"horizon",15},{"observation_max_age",1.}};
    const auto& supplied=request.at("config");
    if (!supplied.is_object()) throw std::invalid_argument("config");
    for (auto it=supplied.begin();it!=supplied.end();++it) {
      if (!cfg.contains(it.key())) throw std::invalid_argument("config key");
      cfg[it.key()]=it.value();
    }
    for (auto it=cfg.begin();it!=cfg.end();++it)
      if (!number(it.value()) || it.value().get<double>()<=0) throw std::invalid_argument("config bounds");
    if (!cfg["horizon"].is_number_integer() || cfg["horizon"]>200 || cfg["dt"].get<double>()>1 ||
        cfg["max_steer"].get<double>()>=std::acos(-1.)/2) throw std::invalid_argument("config limits");
    const auto& state=request.at("state");
    if (!state.is_object()) throw std::invalid_argument("state");
    std::array<double,4> z{};size_t i=0;
    for (const char* key:{"x_m","y_m","yaw_rad","speed_mps"}) {
      if (!number(state.at(key))) throw std::invalid_argument("state value");
      z[i++]=state.at(key).get<double>();
    }
    if (z[3]<0) throw std::invalid_argument("speed");
    const auto& points=request.at("path");
    if (!points.is_array() || points.empty() || points.size()>2048) throw std::invalid_argument("path");
    std::vector<double> path;path.reserve(2*points.size());
    for (const auto& point:points) {
      if (!point.is_array() || point.size()!=2) throw std::invalid_argument("point");
      for (const auto& value:point) {
        if (!number(value) || std::abs(value.get<double>())>1e6) throw std::invalid_argument("coordinate");
        path.push_back(value.get<double>());
      }
    }
    if (!number(request.at("previous_steer")) || std::abs(request.at("previous_steer").get<double>())>cfg["max_steer"].get<double>()+1e-9 ||
        !number(request.at("expires_monotonic_s"))) throw std::invalid_argument("steering/deadline");
    if (request.contains("measured_steer") && (!number(request["measured_steer"]) || std::abs(request["measured_steer"].get<double>())>.7))
      throw std::invalid_argument("actual steering");
    if (request.contains("desired_speed_mps") && !request["desired_speed_mps"].is_null() &&
        (!number(request["desired_speed_mps"]) || request["desired_speed_mps"].get<double>()<=0 ||
         request["desired_speed_mps"].get<double>()>100)) throw std::invalid_argument("desired speed");
    std::array<double,6> model{};i=0;
    for (const char* key:{"dt","wheelbase","max_speed","max_accel","max_steer","steer_rate"}) model[i++]=cfg[key].get<double>();
    return {request,cfg,id,stamp.get<std::int64_t>(),z,model,path,
            request["previous_steer"].get<double>(),request["expires_monotonic_s"].get<double>(),cfg["horizon"].get<int>()};
  } catch (const std::exception&) { throw std::invalid_argument("MPC_INVALID_REQUEST"); }
}
} // namespace vehicle_execution_runtime
