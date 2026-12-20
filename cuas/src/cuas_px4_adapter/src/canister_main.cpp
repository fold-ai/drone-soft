#include "cuas_px4_adapter/canister_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_px4_adapter::CanisterNode>());
  rclcpp::shutdown();
  return 0;
}
