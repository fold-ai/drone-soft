#pragma once

#include "cuas_vision/frame_source.hpp"

#include "cuas_msgs/msg/ownship_state.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_seeker {

/// L0 SIL image source: pinhole-project the truth target onto /camera/image_raw.
class SyntheticCameraNode : public rclcpp::Node {
 public:
  explicit SyntheticCameraNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_truth(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void tick();

  cuas_vision::SyntheticScene scene_;
  cuas::Ownship ownship_{};
  cuas::KinematicState tgt_{};
  bool have_tgt_ = false;
  bool visible_ = true;

  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_truth_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_seeker
