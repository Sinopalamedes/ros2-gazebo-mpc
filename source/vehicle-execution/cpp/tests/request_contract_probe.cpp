#include "vehicle_execution_runtime/mpc_request.hpp"
#include <iostream>
#include <string>
int main() {
  std::string line;
  while (std::getline(std::cin,line)) {
    try {
      auto request=vehicle_execution_runtime::parse_request(nlohmann::json::parse(line));
      std::cout << nlohmann::json{{"valid",true},{"config",request.config},{"budget_s",request.budget()}}.dump() << '\n';
    } catch (const std::exception& error) {
      std::cout << nlohmann::json{{"valid",false},{"error",error.what()}}.dump() << '\n';
    }
  }
}
