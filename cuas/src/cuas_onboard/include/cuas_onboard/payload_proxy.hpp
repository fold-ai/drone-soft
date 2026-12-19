#pragma once

#include "cuas_msgs/msg/effector_command.hpp"
#include "cuas_msgs/msg/effector_status.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_onboard {

/// Black-box effector proxy: arm / fire / abort / inhibit only. No EM internals.
class PayloadProxy : public rclcpp::Node {
 public:
  explicit PayloadProxy(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_cmd(const cuas_msgs::msg::EffectorCommand::SharedPtr msg);

  bool armed_ = false;
  bool fired_ = false;
  bool safed_ = true;

  rclcpp::Subscription<cuas_msgs::msg::EffectorCommand>::SharedPtr sub_;
  rclcpp::Publisher<cuas_msgs::msg::EffectorStatus>::SharedPtr pub_;
};

}  // namespace cuas_onboard
