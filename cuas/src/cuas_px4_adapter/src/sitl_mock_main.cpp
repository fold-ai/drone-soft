#include "cuas_px4_adapter/sitl_mock.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cuas_px4_adapter::SitlMock>());
  rclcpp::shutdown();
  return 0;
}
