#include "cuas_ground/ground_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_ground::GroundNode>());
  rclcpp::shutdown();
  return 0;
}
