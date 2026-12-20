#pragma once

#include "cuas_core/canister.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_vision/pipeline.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/fused_track.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace cuas_seeker {

/// Vanilla ROS 2 seeker: /camera/image_raw in, SeekerMeasurement out.
/// Swap L0 (bag / synthetic publisher) vs later v4l2 by changing the image source only.
class VisionNode : public rclcpp::Node {
 public:
  explicit VisionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_image(const sensor_msgs::msg::Image::SharedPtr msg);
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_fused(const cuas_msgs::msg::FusedTrack::SharedPtr msg);
  void on_des(const cuas_msgs::msg::TargetDesignation::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  bool seeker_lock_allowed() const;

  cuas::HandoverGates gates_{};
  cuas::CameraModel cam_;
  std::unique_ptr<cuas_vision::VisionPipeline> pipe_;
  cuas::Ownship ownship_{};
  cuas::KinematicState fused_{};
  bool have_fused_ = false;
  uint64_t track_id_ = 0;
  bool dnn_idle_in_midcourse_ = true;
  double fused_range_m_ = 0.0;
  double fused_closing_ = 0.0;
  bool require_canister_launch_ = false;
  bool canister_hatch_open_ = false;
  bool canister_airborne_ = true;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::FusedTrack>::SharedPtr sub_fused_;
  rclcpp::Subscription<cuas_msgs::msg::TargetDesignation>::SharedPtr sub_des_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Publisher<cuas_msgs::msg::SeekerMeasurement>::SharedPtr pub_meas_;
  rclcpp::Publisher<cuas_msgs::msg::SeekerMeasurement>::SharedPtr pub_cue_;
};

}  // namespace cuas_seeker
