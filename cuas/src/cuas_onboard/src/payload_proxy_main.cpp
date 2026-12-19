#include "cuas_onboard/payload_proxy.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_onboard::PayloadProxy>());
  rclcpp::shutdown();
  return 0;
}
