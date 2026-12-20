#pragma once

#include "cuas_core/arm_gate.hpp"
#include "cuas_core/canister.hpp"
#include "cuas_core/fov_recapture.hpp"
#include "cuas_core/fusion.hpp"
#include "cuas_core/geofence.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_onboard/conversions.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/effector_command.hpp"
#include "cuas_msgs/msg/fused_track.hpp"
#include "cuas_msgs/msg/mission_mode.hpp"
#include "cuas_msgs/msg/offboard_setpoint.hpp"
#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/safety_inhibits.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/msg/track_update.hpp"
#include "cuas_msgs/srv/request_arm_takeoff.hpp"

#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace cuas_onboard {

class OnboardNode : public rclcpp::Node {
 public:
  explicit OnboardNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_designation(const cuas_msgs::msg::TargetDesignation::SharedPtr msg);
  void on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg);
  void on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg);
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_inhibits(const cuas_msgs::msg::SafetyInhibits::SharedPtr msg);
  void on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void on_arm(const std::shared_ptr<cuas_msgs::srv::RequestArmTakeoff::Request> req,
              std::shared_ptr<cuas_msgs::srv::RequestArmTakeoff::Response> res);
  void tick();

  cuas::ModeConfig mode_cfg_{};
  cuas::GuidanceConfig gcfg_{};
  cuas::HandoverGates gates_{};
  cuas::RecaptureConfig recap_cfg_{};
  cuas::ModeMachine mode_machine_;
  cuas::FusionFilter fusion_;
  cuas::Geofence geofence_;

  std::optional<cuas::Designation> designation_;
  cuas::Ownship ownship_{};
  cuas::SeekerMeasurement seeker_{};
  cuas::SeekerMeasurement last_good_seeker_{};
  bool have_last_good_seeker_ = false;
  cuas::ModeOutput last_mode_{};
  bool arm_granted_ = false;
  bool operator_abort_ = false;
  bool operator_inhibit_ = false;
  bool operator_fire_ = false;
  bool inhibit_people_ = false;
  bool inhibit_ground_ = false;
  bool require_canister_launch_ = false;
  bool canister_airborne_ = true;

  rclcpp::Subscription<cuas_msgs::msg::TargetDesignation>::SharedPtr sub_des_;
  rclcpp::Subscription<cuas_msgs::msg::TrackUpdate>::SharedPtr sub_trk_;
  rclcpp::Subscription<cuas_msgs::msg::SeekerMeasurement>::SharedPtr sub_seek_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::SafetyInhibits>::SharedPtr sub_inh_;
  rclcpp::Subscription<cuas_msgs::msg::OperatorCommand>::SharedPtr sub_op_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Publisher<cuas_msgs::msg::FusedTrack>::SharedPtr pub_fused_;
  rclcpp::Publisher<cuas_msgs::msg::MissionMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<cuas_msgs::msg::OffboardSetpoint>::SharedPtr pub_sp_;
  rclcpp::Publisher<cuas_msgs::msg::EffectorCommand>::SharedPtr pub_eff_;
  rclcpp::Service<cuas_msgs::srv::RequestArmTakeoff>::SharedPtr srv_arm_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_onboard
