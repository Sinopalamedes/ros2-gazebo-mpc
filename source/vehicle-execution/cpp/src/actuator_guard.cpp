// Native alternative to ros/actuator_guard.py; same public topics and expiry semantics.
#include "vehicle_execution_runtime/guard.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>

using Json=nlohmann::json;
using namespace std::chrono_literals;
namespace ve=vehicle_execution_runtime;

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class ActuatorGuard final : public rclcpp::Node {
 public:
  ActuatorGuard() : Node("vehicle_actuator_guard"), expiry_{monotonic()} {
    const char* runtime=std::getenv("VEHICLE_RUNTIME_DIR");
    if (!runtime || !*runtime) throw std::invalid_argument("VEHICLE_RUNTIME_DIR_REQUIRED");
    runtime_=runtime;
    std::ifstream stream(runtime_/"control-config.json");
    if (!stream) throw std::runtime_error("CONTROL_CONFIG_UNREADABLE");
    Json config; stream >> config;
    for (const char* key : {"wheelbase","max_speed","max_steer"})
      if (!config.at(key).is_number()) throw std::invalid_argument("INVALID_GUARD_CONFIG_TYPE");
    limits_={config.at("wheelbase").get<double>(),config.at("max_speed").get<double>(),config.at("max_steer").get<double>()};
    limits_.validate();
    transport_publisher_=transport_.Advertise<gz::msgs::Twist>("/vehicle/actuator/cmd_vel");
    if (!transport_publisher_) throw std::runtime_error("GAZEBO_ADVERTISE_FAILED");
    status_=create_publisher<std_msgs::msg::String>("/vehicle/actuator_status",rclcpp::QoS(1).transient_local());
    subscription_=create_subscription<geometry_msgs::msg::Twist>("/vehicle/cmd_vel",rclcpp::QoS(1),
      [this](const geometry_msgs::msg::Twist& msg) {
        const std::array<double,6> values{msg.linear.x,msg.angular.z,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y};
        if (expiry_.command(limits_.accepts(values),monotonic())) forward(values[0],values[1]);
        else forward(0.,0.);  // Invalid input does not refresh command freshness.
      });
    timer_=create_wall_timer(50ms,[this]() {
      const auto now=monotonic();
      if (expiry_.check(now)) forward(0.,0.);
      save_status(now);
    });
    forward(0.,0.);
  }

  ~ActuatorGuard() override {
    // Gz transport remains independent of ROS shutdown/context validity.
    try { forward(0.,0.); } catch (const std::exception&) {}
  }

 private:
  void forward(double speed,double yaw_rate) {
    gz::msgs::Twist command;
    command.mutable_linear()->set_x(speed); command.mutable_angular()->set_z(yaw_rate);
    if (!transport_publisher_.Publish(command)) throw std::runtime_error("GAZEBO_PUBLISH_FAILED");
  }
  void save_status(double now) {
    Json data={{"command_timeout_s",expiry_.timeout},{"expired",expiry_.expired},{"timeouts",expiry_.timeouts},
      {"captured_monotonic_s",now},{"invalid_commands",expiry_.invalid},{"accepted_commands",expiry_.accepted},
      {"last_command_age_s",now-expiry_.last_command},{"implementation","cpp"}};
    std_msgs::msg::String message; message.data=data.dump(); status_->publish(message);
    const auto temp=runtime_/"actuator-guard.tmp";
    std::ofstream stream(temp); stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << message.data; stream.close();
    std::filesystem::rename(temp,runtime_/"actuator-guard.json");
  }
  ve::Limits limits_{};
  ve::Expiry expiry_;
  std::filesystem::path runtime_;
  gz::transport::Node transport_;
  gz::transport::Node::Publisher transport_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try { rclcpp::spin(std::make_shared<ActuatorGuard>()); }
  catch (const std::exception& error) { std::cerr << error.what() << '\n'; result=1; }
  rclcpp::shutdown();
  return result;
}
