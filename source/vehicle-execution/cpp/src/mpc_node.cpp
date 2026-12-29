// Optional native baseline service: same JSON identity/deadline/TF boundary, no vehicle actuation.
#include "vehicle_execution_runtime/mpc_request.hpp"
#include "vehicle_execution_runtime/baseline_api.h"
#include "vehicle_execution_runtime/baseline_extended.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>

namespace ve=vehicle_execution_runtime;
using Json=nlohmann::json;
using namespace std::chrono_literals;
double now_seconds() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
static std::atomic<bool> requested{false};
void request_shutdown(int) {requested.store(true,std::memory_order_relaxed);}

class MpcNode final : public rclcpp::Node {
 public:
  MpcNode() : Node("vehicle_mpc") {
    if (const char* value=std::getenv("VEHICLE_CONTROLLER");value && std::string(value)!="baseline")
      throw std::invalid_argument("CPP_NODE_BASELINE_ONLY");
    if (const char* value=std::getenv("VEHICLE_CONTROLLER_CONFIG");value && *value) {
      std::ifstream stream(value);Json settings;stream>>settings;
      settings_=ve::baseline_settings(settings);
    }
    if (ve_baseline_abi_version()!=1) throw std::invalid_argument("CPP_BASELINE_ABI_MISMATCH");
    if (const char* value=std::getenv("VEHICLE_RUNTIME_DIR");value && *value) runtime_=value;
    buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_=std::make_unique<tf2_ros::TransformListener>(*buffer_,this,false);
    publisher_=create_publisher<std_msgs::msg::String>("/vehicle/mpc/result",10);
    subscription_=create_subscription<std_msgs::msg::String>("/vehicle/mpc/request",10,
      [this](const std_msgs::msg::String& message) {receive(message.data);});
    timer_=create_wall_timer(5ms,[this]() {compute();});
  }
  ~MpcNode() override {
    if (runtime_.empty()) return;
    try {
      std::ofstream stream(runtime_/"mpc-request-trace.jsonl");stream.exceptions(std::ios::badbit|std::ios::failbit);
      for (const auto& event:trace_) stream<<event.dump()<<'\n';
      stream.close();
      std::ofstream summary(runtime_/"mpc-request-trace-summary.json");
      summary<<Json{{"samples",trace_.size()},{"dropped",dropped_},{"capacity",8192},{"implementation","cpp"}}.dump();
    } catch (const std::exception& error) {std::cerr<<"Optional native trace save failed: "<<error.what()<<'\n';}
  }
 private:
  struct Pending {ve::MpcRequest request;double received;};
  void trace(const std::string& event,const Json& request,Json details=Json::object()) {
    if (runtime_.empty()) return;
    Json row={{"event",event},{"monotonic_s",now_seconds()},{"request_id",nullptr}};
    if (request.contains("request_id") && request["request_id"].is_string() &&
        ve::codepoints(request["request_id"].get<std::string>())<=128) row["request_id"]=request["request_id"];
    for (const char* key:{"stamp","sent_monotonic_s","expires_monotonic_s"})
      if (request.contains(key) && ve::number(request[key])) row[key]=request[key];
    row.update(details);
    if (trace_.size()==8192) {trace_.pop_front();++dropped_;}
    trace_.push_back(std::move(row));
  }
  void reply(const Json& request,Json result) {
    result["request_id"]=request.value("request_id",Json());result["stamp"]=request.value("stamp",Json());
    std_msgs::msg::String message;message.data=result.dump();publisher_->publish(message);
    trace("reply_published",request,{{"error",result.value("error",Json())},{"diagnostic",result.value("diagnostic",Json::object())}});
  }
  void receive(const std::string& text) {
    const double received=now_seconds();Json request;
    if (ve::codepoints(text)>1000000) {++rejected_;return;}
    try {request=Json::parse(text);if (!request.is_object()) throw std::invalid_argument("object");}
    catch(const std::exception&) {++rejected_;return;}
    trace("received",request,{{"callback_entered_monotonic_s",received}});
    try {
      auto parsed=ve::parse_request(request);
      if (parsed.expires<=now_seconds()) throw std::invalid_argument("MPC_EXPIRED_REQUEST");
      if (parsed.expires>now_seconds()+parsed.budget()+.01) throw std::invalid_argument("MPC_INVALID_DEADLINE");
      if (pending_) reply(pending_->request.original,{{"error","MPC_SUPERSEDED"}});
      pending_=Pending{std::move(parsed),received};
      trace("immediate_compute",request);
      compute();
    } catch(const std::exception& error) {
      ++rejected_;
      if (request.contains("request_id") && request["request_id"].is_string()) reply(request,{{"error",error.what()}});
    }
  }
  void compute() {
    if (!pending_) return;
    const Json original=pending_->request.original;
    const auto& request=pending_->request;
    const double started=now_seconds(),received=pending_->received,deadline=request.expires;
    trace("compute_start",original);
    Json timing={{"server_queue_and_tf_wait_s",started-received}},result;
    try {
      if (now_seconds()>=deadline) throw std::invalid_argument("MPC_EXPIRED_REQUEST");
      const tf2::TimePoint stamp{std::chrono::nanoseconds(request.stamp)};
      const auto transform=buffer_->lookupTransform("rear_axle","world",stamp).transform;
      const auto pose=buffer_->lookupTransform("world","rear_axle",stamp).transform;
      const double transformed=now_seconds();timing["server_tf_lookup_s"]=transformed-started;
      if (now_seconds()>=deadline) throw std::invalid_argument("MPC_EXPIRED_REQUEST");
      const auto& q=pose.rotation;
      const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
      const double yaw_error=std::atan2(std::sin(yaw-request.state[2]),std::cos(yaw-request.state[2]));
      if (std::hypot(pose.translation.x-request.state[0],pose.translation.y-request.state[1])>.001 || std::abs(yaw_error)>.001)
        throw std::invalid_argument("TF_STATE_MISMATCH");
      auto path=request.path;
      const auto& rotation=transform.rotation;
      const double norm=std::sqrt(rotation.x*rotation.x+rotation.y*rotation.y+rotation.z*rotation.z+rotation.w*rotation.w);
      if (!std::isfinite(norm) || norm<1e-12) throw std::invalid_argument("TF_INVALID_TRANSFORM");
      const double x=rotation.x/norm,y=rotation.y/norm,z=rotation.z/norm,w=rotation.w/norm;
      const double r00=1-2*(y*y+z*z),r01=2*(x*y-z*w),r10=2*(x*y+z*w),r11=1-2*(x*x+z*z);
      for (size_t i=0;i<path.size();i+=2) {
        if (now_seconds()>=deadline) throw std::invalid_argument("MPC_COMPUTE_DEADLINE");
        const double px=path[i],py=path[i+1];
        path[i]=r00*px+r01*py+transform.translation.x;path[i+1]=r10*px+r11*py+transform.translation.y;
      }
      const double prepared=now_seconds();timing["server_reference_transform_s"]=prepared-transformed;
      trace("controller_start",original);
      auto local_request=request;local_request.state={0.,0.,0.,request.state[3]};local_request.path=std::move(path);
      result=ve::baseline_solve(local_request,settings_);
      const double finished=now_seconds();timing["server_controller_s"]=finished-prepared;
      if (finished>=deadline) throw std::invalid_argument("MPC_COMPUTE_DEADLINE");
      Json diagnostic=result["diagnostic"];
      diagnostic.update(Json{{"solve_duration_s",finished-prepared},
        {"controller_node","vehicle_mpc"},{"control_frame","rear_axle"},{"controller_backend","baseline"},
        {"prediction_frame","rear_axle"},{"tf_stamp_ns",request.stamp},{"server_elapsed_s",now_seconds()-received},
        {"computation_backend","cpp"},{"node_implementation","cpp"},{"native_abi_version",1},{"native_extension_version",1}});
      diagnostic.update(timing);
      result["diagnostic"]=diagnostic;
    } catch(const tf2::TransformException& error) {
      trace("tf_wait",original,{{"detail",error.what()}});
      if (now_seconds()<deadline) return;
      result={{"error","TF_UNAVAILABLE"},{"detail",error.what()}};
    } catch(const std::exception& error) {result={{"error",error.what()}};}
    pending_.reset();
    if (result.contains("error")) {timing["server_elapsed_s"]=now_seconds()-received;result["diagnostic"]=timing;}
    reply(original,result);
  }
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  ve::BaselineSettings settings_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<Pending> pending_;
  std::filesystem::path runtime_;
  std::deque<Json> trace_;
  size_t dropped_=0,rejected_=0;
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,request_shutdown);std::signal(SIGTERM,request_shutdown);
  int result=0;
  try {
    auto node=std::make_shared<MpcNode>();rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
    while (rclcpp::ok() && !requested.load(std::memory_order_relaxed)) executor.spin_once(50ms);
    executor.remove_node(node);node.reset();
  } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';result=1;}
  rclcpp::shutdown();return result;
}
