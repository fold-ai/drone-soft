#pragma once

#include "cuas_core/mcu_inhibit_socket.hpp"

#include "cuas_msgs/msg/effector_command.hpp"
#include "cuas_msgs/msg/effector_status.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_onboard {

/// Black-box effector proxy: arm / fire / abort / inhibit only. No EM internals.
/// Software two-gate AND is series-ANDed with the SIL MCU ENABLE discrete (socket).
class PayloadProxy : public rclcpp::Node {
 public:
  explicit PayloadProxy(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_cmd(const cuas_msgs::msg::EffectorCommand::SharedPtr msg);
  void poll_mcu();
  void publish_status();

  bool armed_ = false;
  bool fired_ = false;
  bool safed_ = true;
  bool mcu_enable_ = false;
  std::string mcu_reason_ = "disconnected";
  double mcu_watchdog_s_ = 0.10;
  std::string mcu_socket_path_;
  cuas::McuInhibitSocketClient mcu_;

  rclcpp::Subscription<cuas_msgs::msg::EffectorCommand>::SharedPtr sub_;
  rclcpp::Publisher<cuas_msgs::msg::EffectorStatus>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_onboard
