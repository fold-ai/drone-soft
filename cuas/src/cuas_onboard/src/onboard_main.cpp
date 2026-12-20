#include "cuas_onboard/onboard_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_onboard::OnboardNode>());
  rclcpp::shutdown();
  return 0;
}
