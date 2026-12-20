#pragma once

#include "cuas_vision/frame_source.hpp"

#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_seeker {

/// L0 SIL image source: pinhole-project the truth target onto /camera/image_raw.
/// E2E: 1–3 m class drone, optional bird distractor, one-shot FOV loss after lock.
class SyntheticCameraNode : public rclcpp::Node {
 public:
  explicit SyntheticCameraNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_truth(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg);
  void tick();
  bool drone_visible_now() const;

  cuas_vision::SyntheticScene scene_;
  cuas_vision::SyntheticActors actors_{};
  cuas::Ownship ownship_{};
  cuas::KinematicState tgt_{};
  bool have_tgt_ = false;
  double fov_loss_after_lock_s_{0.0};
  double fov_loss_duration_s_{0.0};
  double lock_s_{-1.0};
  bool fov_loss_done_{false};

  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_truth_;
  rclcpp::Subscription<cuas_msgs::msg::SeekerMeasurement>::SharedPtr sub_seek_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_seeker
