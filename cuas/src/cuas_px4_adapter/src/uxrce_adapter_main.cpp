#include "cuas_px4_adapter/uxrce_adapter.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_px4_adapter::UxrceAdapter>());
  rclcpp::shutdown();
  return 0;
}
