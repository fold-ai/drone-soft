#pragma once

#include "cuas_core/kinematics.hpp"
#include "cuas_core/types.hpp"

#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/safety_inhibits.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/msg/track_update.hpp"
#include "cuas_msgs/srv/designate_target.hpp"
#include "cuas_msgs/srv/request_arm_takeoff.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_ground {

class GroundNode : public rclcpp::Node {
 public:
  explicit GroundNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_designate(const std::shared_ptr<cuas_msgs::srv::DesignateTarget::Request> req,
                    std::shared_ptr<cuas_msgs::srv::DesignateTarget::Response> res);
  void tick();
  void maybe_auto();
  cuas_msgs::msg::TrackUpdate make_track(double t_now) const;

  uint64_t track_id_{42};
  uint32_t seq_{0};
  uint32_t designation_seq_{0};
  bool designated_{false};
  bool publish_tracks_{true};
  bool auto_designate_{false};
  bool auto_arm_{false};
  bool arm_sent_{false};
  double dropout_after_s_{0.0};
  double abort_after_s_{0.0};
  double start_s_{0.0};
  bool start_set_{false};
  bool abort_sent_{false};
  cuas::KinematicState target_{};
  int time_sync_quality_{3};

  rclcpp::Publisher<cuas_msgs::msg::TargetDesignation>::SharedPtr pub_des_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_trk_;
  rclcpp::Publisher<cuas_msgs::msg::OperatorCommand>::SharedPtr pub_op_;
  rclcpp::Publisher<cuas_msgs::msg::SafetyInhibits>::SharedPtr pub_inh_;
  rclcpp::Publisher<cuas_msgs::msg::OwnshipState>::SharedPtr pub_truth_;
  rclcpp::Service<cuas_msgs::srv::DesignateTarget>::SharedPtr srv_des_;
  rclcpp::Client<cuas_msgs::srv::RequestArmTakeoff>::SharedPtr cli_arm_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_ground
