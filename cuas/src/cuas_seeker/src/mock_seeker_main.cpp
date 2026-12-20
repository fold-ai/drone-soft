#include "cuas_seeker/mock_seeker_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_seeker::MockSeekerNode>());
  rclcpp::shutdown();
  return 0;
}
