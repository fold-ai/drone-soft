#include "cuas_seeker/vision_node.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_seeker::VisionNode>());
  rclcpp::shutdown();
  return 0;
}
