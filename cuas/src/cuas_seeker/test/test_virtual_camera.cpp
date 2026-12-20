#include "cuas_seeker/synthetic_camera_node.hpp"
#include "cuas_seeker/vision_node.hpp"

#include "cuas_msgs/msg/fused_track.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <gtest/gtest.h>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <thread>

using namespace std::chrono_literals;

namespace {

rclcpp::NodeOptions opts_with(std::initializer_list<std::pair<std::string, rclcpp::ParameterValue>> params) {
  rclcpp::NodeOptions o;
  o.use_global_arguments(false);
  for (const auto& [name, value] : params) {
    o.append_parameter_override(name, value);
  }
  return o;
}

cuas_msgs::msg::OwnshipState own_at(const rclcpp::Node& n, double north, double east, double down) {
  cuas_msgs::msg::OwnshipState o;
  o.header.stamp = n.now();
  o.state.position = {north, east, down};
  o.state.velocity = {0.0, 0.0, 0.0};
  o.yaw = 0.0;
  o.q = {1.0, 0.0, 0.0, 0.0};
  o.offboard_active = true;
  o.frame = 0;
  return o;
}

cuas_msgs::msg::OwnshipState tgt_at(const rclcpp::Node& n, double north, double east, double down) {
  auto t = own_at(n, north, east, down);
  t.state.velocity = {-3.0, 0.0, 0.0};
  t.offboard_active = false;
  return t;
}

int dark_pixels(const sensor_msgs::msg::Image& img) {
  int n = 0;
  for (size_t i = 0; i + 2 < img.data.size(); i += 3) {
    if (img.data[i] < 50 && img.data[i + 1] < 50 && img.data[i + 2] < 50) {
      ++n;
    }
  }
  return n;
}

template <typename Pred>
bool wait_for(rclcpp::executors::SingleThreadedExecutor& exec, Pred pred,
              std::chrono::milliseconds timeout, const std::function<void()>& pulse) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    pulse();
    exec.spin_some();
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  pulse();
  exec.spin_some();
  return pred();
}

}  // namespace

class VirtualCamera : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(VirtualCamera, PublishesBgr8SkyWithoutTarget) {
  auto cam = std::make_shared<cuas_seeker::SyntheticCameraNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"width", rclcpp::ParameterValue(640)},
      {"height", rclcpp::ParameterValue(480)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("virt_cam_sky_helper", opts_with({}));
  const auto qos = rclcpp::QoS(5).best_effort();
  std::optional<sensor_msgs::msg::Image> last;
  auto sub = helper->create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", qos, [&](const sensor_msgs::msg::Image& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cam);
  exec.add_node(helper);
  ASSERT_TRUE(wait_for(exec, [&] { return last.has_value(); }, 2s, [] {}));
  EXPECT_EQ(last->encoding, "bgr8");
  EXPECT_EQ(last->width, 640u);
  EXPECT_EQ(last->height, 480u);
  EXPECT_EQ(last->header.frame_id, "camera");
  EXPECT_EQ(last->data.size(), static_cast<size_t>(last->step * last->height));
  EXPECT_LT(dark_pixels(*last), 20);
}

TEST_F(VirtualCamera, RendersTwoMeterDroneInFov) {
  auto cam = std::make_shared<cuas_seeker::SyntheticCameraNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"wingspan_m", rclcpp::ParameterValue(2.0)},
      {"clamp_1_3m_drone", rclcpp::ParameterValue(true)},
      {"visible", rclcpp::ParameterValue(true)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("virt_cam_drone_helper", opts_with({}));
  const auto qos = rclcpp::QoS(5).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  std::optional<sensor_msgs::msg::Image> last;
  auto sub = helper->create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", qos, [&](const sensor_msgs::msg::Image& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cam);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_own->publish(own_at(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(tgt_at(*helper, 28.0, 0.3, -7.0));
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && dark_pixels(*last) > 30; }, 2s, pulse));
  EXPECT_EQ(last->encoding, "bgr8");
}

TEST_F(VirtualCamera, FovLossHidesDroneAfterUasLock) {
  auto cam = std::make_shared<cuas_seeker::SyntheticCameraNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"wingspan_m", rclcpp::ParameterValue(2.0)},
      {"clamp_1_3m_drone", rclcpp::ParameterValue(true)},
      {"fov_loss_after_lock_s", rclcpp::ParameterValue(0.15)},
      {"fov_loss_duration_s", rclcpp::ParameterValue(1.50)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("virt_cam_fov_helper", opts_with({}));
  const auto qos = rclcpp::QoS(5).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  auto pub_seek = helper->create_publisher<cuas_msgs::msg::SeekerMeasurement>("/cuas/seeker/measurement", qos);
  int dark_hi = 0;
  int dark_lo = 100000;
  auto sub = helper->create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", qos, [&](const sensor_msgs::msg::Image& m) {
        const int d = dark_pixels(m);
        dark_hi = std::max(dark_hi, d);
        dark_lo = std::min(dark_lo, d);
      });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cam);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_own->publish(own_at(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(tgt_at(*helper, 28.0, 0.3, -7.0));
    cuas_msgs::msg::SeekerMeasurement s;
    s.header.stamp = helper->now();
    s.locked = true;
    s.classification = 1;  // UAS
    pub_seek->publish(s);
  };
  ASSERT_TRUE(wait_for(exec, [&] { return dark_hi > 30 && dark_lo < 15; }, 3s, pulse));
}

TEST_F(VirtualCamera, BlobVisionLocksTwoMeterVirtualDrone) {
  auto cam = std::make_shared<cuas_seeker::SyntheticCameraNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"wingspan_m", rclcpp::ParameterValue(2.0)},
      {"clamp_1_3m_drone", rclcpp::ParameterValue(true)},
      {"bird_enabled", rclcpp::ParameterValue(true)},
      {"bird_wingspan_m", rclcpp::ParameterValue(0.90)},
      {"bird_az_offset_rad", rclcpp::ParameterValue(0.42)},
  }));
  auto vision = std::make_shared<cuas_seeker::VisionNode>(opts_with({
      {"backend", rclcpp::ParameterValue(std::string("opencv_blob"))},
      {"r_seeker_min_m", rclcpp::ParameterValue(1.0)},
      {"r_seeker_lock_m", rclcpp::ParameterValue(80.0)},
      {"min_quality", rclcpp::ParameterValue(0.25)},
      {"target_size_m", rclcpp::ParameterValue(2.0)},
      {"lock_min_conf", rclcpp::ParameterValue(0.15)},
      {"lock_min_box_side_px", rclcpp::ParameterValue(4.0)},
      {"lock_min_box_area_px", rclcpp::ParameterValue(16.0)},
      {"lock_quality_min", rclcpp::ParameterValue(0.15)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("virt_vision_helper", opts_with({}));
  const auto qos = rclcpp::QoS(5).best_effort();
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  auto pub_fused = helper->create_publisher<cuas_msgs::msg::FusedTrack>("/cuas/onboard/fused_track", qos);
  auto pub_des = helper->create_publisher<cuas_msgs::msg::TargetDesignation>(
      "/cuas/ground/target_designation", latch);
  std::optional<cuas_msgs::msg::SeekerMeasurement> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cam);
  exec.add_node(vision);
  exec.add_node(helper);

  cuas_msgs::msg::TargetDesignation d;
  d.header.stamp = helper->now();
  d.track_id = 42;
  d.designated_at = d.header.stamp;
  d.frame = 0;
  d.last_state.position = {28.0, 0.3, -7.0};
  d.last_state.velocity = {-3.0, 0.0, 0.0};
  d.classification = 1;
  d.engage_authorized = true;
  d.designation_seq = 1;
  pub_des->publish(d);

  auto pulse = [&] {
    pub_own->publish(own_at(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(tgt_at(*helper, 28.0, 0.3, -7.0));
    cuas_msgs::msg::FusedTrack f;
    f.header.stamp = helper->now();
    f.track_id = 42;
    f.frame = 0;
    f.state.position = {28.0, 0.3, -7.0};
    f.state.velocity = {-3.0, 0.0, 0.0};
    const double dn = 28.0;
    const double de = 0.3;
    const double dd = -2.0;
    f.range_m = std::sqrt(dn * dn + de * de + dd * dd);
    pub_fused->publish(f);
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->locked; }, 4s, pulse));
  EXPECT_TRUE(last->associated);
  EXPECT_EQ(last->associated_track_id, 42u);
  EXPECT_FALSE(last->range_valid);
  EXPECT_EQ(last->backend, "opencv_blob");
  EXPECT_EQ(last->classification, 1u);
}

TEST_F(VirtualCamera, BirdOnlyDoesNotLock) {
  auto cam = std::make_shared<cuas_seeker::SyntheticCameraNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"visible", rclcpp::ParameterValue(false)},
      {"bird_enabled", rclcpp::ParameterValue(true)},
      {"bird_wingspan_m", rclcpp::ParameterValue(0.90)},
      {"bird_az_offset_rad", rclcpp::ParameterValue(0.0)},
  }));
  auto vision = std::make_shared<cuas_seeker::VisionNode>(opts_with({
      {"backend", rclcpp::ParameterValue(std::string("opencv_blob"))},
      {"r_seeker_min_m", rclcpp::ParameterValue(1.0)},
      {"r_seeker_lock_m", rclcpp::ParameterValue(80.0)},
      {"min_quality", rclcpp::ParameterValue(0.25)},
      {"lock_min_conf", rclcpp::ParameterValue(0.15)},
      {"lock_quality_min", rclcpp::ParameterValue(0.15)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("virt_bird_helper", opts_with({}));
  const auto qos = rclcpp::QoS(5).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  auto pub_fused = helper->create_publisher<cuas_msgs::msg::FusedTrack>("/cuas/onboard/fused_track", qos);
  int samples = 0;
  int locked = 0;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) {
        ++samples;
        if (m.locked) {
          ++locked;
        }
      });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cam);
  exec.add_node(vision);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_own->publish(own_at(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(tgt_at(*helper, 28.0, 0.0, -7.0));
    cuas_msgs::msg::FusedTrack f;
    f.header.stamp = helper->now();
    f.track_id = 7;
    f.state.position = {28.0, 0.0, -7.0};
    f.range_m = 28.1;
    pub_fused->publish(f);
  };
  ASSERT_TRUE(wait_for(exec, [&] { return samples >= 8; }, 3s, pulse));
  EXPECT_EQ(locked, 0);
}
