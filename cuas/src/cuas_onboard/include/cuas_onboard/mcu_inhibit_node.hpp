#pragma once

#include "cuas_core/mcu_inhibit_socket.hpp"

#include "cuas_msgs/msg/effector_status.hpp"
#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/safety_inhibits.hpp"

#include <mutex>
#include <rclcpp/rclcpp.hpp>

namespace cuas_onboard {

/// Independent SIL inhibit-board process. Own process, own socket. GNC cannot
/// talk past it: payload_proxy must AND this ENABLE discrete. NET/INERT only.
class McuInhibitNode : public rclcpp::Node {
 public:
  explicit McuInhibitNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_inhibits(const cuas_msgs::msg::SafetyInhibits::SharedPtr msg);
  void on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg);
  void tick();

  std::mutex mu_;
  cuas::McuInhibitInput sense_{};
  cuas::McuInhibitConfig cfg_{};
  cuas::McuInhibitSocketServer server_;
  uint32_t seq_ = 0;
  bool abort_latched_ = false;

  rclcpp::Subscription<cuas_msgs::msg::SafetyInhibits>::SharedPtr sub_inh_;
  rclcpp::Subscription<cuas_msgs::msg::OperatorCommand>::SharedPtr sub_op_;
  rclcpp::Publisher<cuas_msgs::msg::EffectorStatus>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_onboard
