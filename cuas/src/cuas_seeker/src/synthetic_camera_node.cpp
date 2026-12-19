#include "cuas_seeker/synthetic_camera_node.hpp"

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
  visible_ = get_parameter("visible").as_bool();
  scene_ = cuas_vision::SyntheticScene(
      cuas::CameraModel::from_fov(get_parameter("width").as_int(), get_parameter("height").as_int(),
                                  get_parameter("fov_az_rad").as_double(),
                                  get_parameter("fov_el_rad").as_double()),
      get_parameter("wingspan_m").as_double());
  const auto qos = rclcpp::QoS(5).best_effort();
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&SyntheticCameraNode::on_ownship, this, std::placeholders::_1));
  sub_truth_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/ground/truth_target", qos,
      std::bind(&SyntheticCameraNode::on_truth, this, std::placeholders::_1));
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

void SyntheticCameraNode::tick() {
  const cv::Mat bgr = scene_.render(ownship_, have_tgt_ ? tgt_ : cuas::KinematicState{}, visible_);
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
