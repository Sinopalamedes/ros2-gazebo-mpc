#include "vehicle_execution_runtime/guard.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <string>
int main() {
  std::string line;
  while (std::getline(std::cin,line)) {
    try {
      const auto data=nlohmann::json::parse(line);
      vehicle_execution_runtime::Limits cfg{data.at("wheelbase"),data.at("max_speed"),data.at("max_steer")};
      cfg.validate();
      auto values=data.at("command").get<std::array<double,6>>();
      const bool valid=cfg.accepts(values);
      std::cout << nlohmann::json{{"accepted",valid},{"speed",valid?values[0]:0.},{"yaw_rate",valid?values[1]:0.}}.dump() << '\n';
    } catch (const std::exception& error) {
      std::cout << nlohmann::json{{"error",error.what()}}.dump() << '\n';
    }
  }
}
