#pragma once

#include "cuas_core/canister.hpp"
#include "cuas_core/seeker_interface.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"

#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace cuas_seeker {

class MockSeekerNode : public rclcpp::Node {
 public:
  explicit MockSeekerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_truth(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void tick();
  bool seeker_lock_allowed() const;

  cuas::MockEoIrSeeker seeker_;
  cuas::Ownship ownship_{};
  std::optional<cuas::KinematicState> truth_;
  bool enabled_{true};
  uint64_t track_id_{42};
  bool require_canister_launch_{false};
  bool canister_hatch_open_{false};
  bool canister_airborne_{true};

  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_truth_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Publisher<cuas_msgs::msg::SeekerMeasurement>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_seeker
