#include "cuas_px4_adapter/offboard_sink.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_px4_adapter::OffboardSink>());
  rclcpp::shutdown();
  return 0;
}
