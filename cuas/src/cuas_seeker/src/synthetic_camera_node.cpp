#include "cuas_seeker/synthetic_camera_node.hpp"

#include "cuas_core/types.hpp"
#include "cuas_onboard/conversions.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace cuas_seeker {

SyntheticCameraNode::SyntheticCameraNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("synthetic_camera", options),
      scene_(cuas::CameraModel::from_fov(640, 480, 1.745, 1.22), 0.40) {
  declare_parameter("rate_hz", 40.0);
  declare_parameter("visible", true);
  declare_parameter("wingspan_m", 0.40);
  declare_parameter("width", 640);
  declare_parameter("height", 480);
  declare_parameter("fov_az_rad", 1.745);
  declare_parameter("fov_el_rad", 1.22);
  declare_parameter("clamp_1_3m_drone", false);
  declare_parameter("bird_enabled", false);
  declare_parameter("bird_wingspan_m", 0.90);
  declare_parameter("bird_az_offset_rad", 0.42);
  declare_parameter("bird_el_offset_rad", 0.10);
  declare_parameter("fov_loss_after_lock_s", 0.0);
  declare_parameter("fov_loss_duration_s", 0.0);
  declare_parameter("require_canister_launch", false);

  require_canister_launch_ = get_parameter("require_canister_launch").as_bool();
  canister_airborne_ = !require_canister_launch_;
  canister_hatch_open_ = !require_canister_launch_;

  actors_.drone_visible = get_parameter("visible").as_bool();
  double wingspan = get_parameter("wingspan_m").as_double();
  if (get_parameter("clamp_1_3m_drone").as_bool()) {
    wingspan = cuas_vision::clamp_drone_wingspan_m(wingspan);
  }
  actors_.drone_wingspan_m = wingspan;
  actors_.bird_enabled = get_parameter("bird_enabled").as_bool();
  actors_.bird_wingspan_m = get_parameter("bird_wingspan_m").as_double();
  actors_.bird_az_offset_rad = get_parameter("bird_az_offset_rad").as_double();
  actors_.bird_el_offset_rad = get_parameter("bird_el_offset_rad").as_double();
  fov_loss_after_lock_s_ = get_parameter("fov_loss_after_lock_s").as_double();
  fov_loss_duration_s_ = get_parameter("fov_loss_duration_s").as_double();

  scene_ = cuas_vision::SyntheticScene(
      cuas::CameraModel::from_fov(get_parameter("width").as_int(), get_parameter("height").as_int(),
                                  get_parameter("fov_az_rad").as_double(),
                                  get_parameter("fov_el_rad").as_double()),
      wingspan);

  const auto qos = rclcpp::QoS(5).best_effort();
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&SyntheticCameraNode::on_ownship, this, std::placeholders::_1));
  sub_truth_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/ground/truth_target", qos,
      std::bind(&SyntheticCameraNode::on_truth, this, std::placeholders::_1));
  sub_seek_ = create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos,
      std::bind(&SyntheticCameraNode::on_seeker, this, std::placeholders::_1));
  if (require_canister_launch_) {
    const auto qos_can = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_can,
        std::bind(&SyntheticCameraNode::on_canister, this, std::placeholders::_1));
  }
  pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", qos);
  const double rate = std::max(10.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&SyntheticCameraNode::tick, this));
}

void SyntheticCameraNode::on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  ownship_ = cuas_onboard::from_msg(*msg);
}

void SyntheticCameraNode::on_truth(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  tgt_ = cuas_onboard::from_msg(msg->state);
  have_tgt_ = true;
}

void SyntheticCameraNode::on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg) {
  if (lock_s_ < 0.0 && msg->locked &&
      msg->classification == static_cast<uint8_t>(cuas::Classification::Uas)) {
    lock_s_ = now().seconds();
  }
}

void SyntheticCameraNode::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_hatch_open_ = msg->hatch_open;
  canister_airborne_ = msg->airborne &&
                       cuas::canister_allows_seeker_lock(static_cast<cuas::CanisterPhase>(msg->phase));
}

bool SyntheticCameraNode::seeker_lock_allowed() const {
  if (!require_canister_launch_) {
    return true;
  }
  return cuas::canister_allows_seeker_lock(canister_hatch_open_, canister_airborne_);
}

bool SyntheticCameraNode::drone_visible_now() const {
  if (!actors_.drone_visible) {
    return false;
  }
  if (fov_loss_after_lock_s_ <= 0.0 || fov_loss_duration_s_ <= 0.0 || lock_s_ < 0.0 || fov_loss_done_) {
    return true;
  }
  const double age = now().seconds() - lock_s_;
  return !(age >= fov_loss_after_lock_s_ && age < fov_loss_after_lock_s_ + fov_loss_duration_s_);
}

void SyntheticCameraNode::tick() {
  cuas_vision::SyntheticActors a = actors_;
  const bool sky_fov = seeker_lock_allowed();
  a.tube_occluded = !sky_fov;
  a.drone_visible = sky_fov && drone_visible_now();
  if (!sky_fov) {
    a.bird_enabled = false;
  }
  if (lock_s_ >= 0.0 && !fov_loss_done_ && fov_loss_duration_s_ > 0.0) {
    const double age = now().seconds() - lock_s_;
    if (age >= fov_loss_after_lock_s_ + fov_loss_duration_s_) {
      fov_loss_done_ = true;
      a.drone_visible = sky_fov && actors_.drone_visible;
    }
  }
  const cv::Mat bgr = scene_.render(ownship_, have_tgt_ ? tgt_ : cuas::KinematicState{}, a);
  sensor_msgs::msg::Image img;
  img.header.stamp = now();
  img.header.frame_id = "camera";
  img.height = static_cast<uint32_t>(bgr.rows);
  img.width = static_cast<uint32_t>(bgr.cols);
  img.encoding = "bgr8";
  img.step = static_cast<uint32_t>(bgr.step);
  img.data.resize(img.step * img.height);
  std::memcpy(img.data.data(), bgr.data, img.data.size());
  pub_->publish(img);
}

}  // namespace cuas_seeker
