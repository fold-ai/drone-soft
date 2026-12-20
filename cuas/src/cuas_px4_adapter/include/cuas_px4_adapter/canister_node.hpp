#pragma once

#include "cuas_core/canister.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/ground_station_status.hpp"
#include "cuas_msgs/msg/operator_command.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_px4_adapter {

/// SIL ground canister: GPS/att init in tube, hatch after HITL ARM, vertical eject.
class CanisterNode : public rclcpp::Node {
 public:
  explicit CanisterNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_status(const cuas_msgs::msg::GroundStationStatus::SharedPtr msg);
  void on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg);
  void tick();
  void publish_status(const cuas::CanisterOutput& o);

  cuas::CanisterMachine machine_;
  bool designated_{false};
  bool deadman_ok_{false};
  bool arm_requested_{false};
  bool abort_latched_{false};
  bool operator_abort_{false};
  bool inhibit_{false};

  rclcpp::Subscription<cuas_msgs::msg::GroundStationStatus>::SharedPtr sub_st_;
  rclcpp::Subscription<cuas_msgs::msg::OperatorCommand>::SharedPtr sub_op_;
  rclcpp::Publisher<cuas_msgs::msg::CanisterStatus>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_px4_adapter
