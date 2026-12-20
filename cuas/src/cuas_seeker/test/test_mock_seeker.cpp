#include "cuas_seeker/mock_seeker_node.hpp"

#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"

#include <chrono>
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

cuas_msgs::msg::OwnshipState pose(const rclcpp::Node& n, double north, double east, double down) {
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

class MockSeekerVirtual : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(MockSeekerVirtual, CloseTargetLocksUas) {
  auto seeker = std::make_shared<cuas_seeker::MockSeekerNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"lock_range_m", rclcpp::ParameterValue(60.0)},
      {"track_id", rclcpp::ParameterValue(static_cast<int64_t>(42))},
      {"classification", rclcpp::ParameterValue(static_cast<int64_t>(1))},
  }));
  auto helper = std::make_shared<rclcpp::Node>("mock_seeker_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  std::optional<cuas_msgs::msg::SeekerMeasurement> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(seeker);
  exec.add_node(helper);

  auto pulse = [&] {
    pub_own->publish(pose(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(pose(*helper, 20.0, 0.0, -5.0));
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->locked; }, 2s, pulse));
  EXPECT_EQ(last->backend, "mock");
  EXPECT_TRUE(last->associated);
  EXPECT_FALSE(last->range_valid);
  EXPECT_EQ(last->classification, 1u);
  EXPECT_EQ(last->associated_track_id, 42u);
  EXPECT_GT(last->quality, 0.5);
  EXPECT_NEAR(last->range_m, 20.0, 3.0);
}

TEST_F(MockSeekerVirtual, FarTargetDoesNotLock) {
  auto seeker = std::make_shared<cuas_seeker::MockSeekerNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"lock_range_m", rclcpp::ParameterValue(60.0)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("mock_seeker_far_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  int locked = 0;
  int samples = 0;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) {
        ++samples;
        if (m.locked) {
          ++locked;
        }
      });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(seeker);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_own->publish(pose(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(pose(*helper, 200.0, 0.0, -5.0));
  };
  ASSERT_TRUE(wait_for(exec, [&] { return samples >= 5; }, 2s, pulse));
  EXPECT_EQ(locked, 0);
}

TEST_F(MockSeekerVirtual, DisabledPublishesUnlocked) {
  auto seeker = std::make_shared<cuas_seeker::MockSeekerNode>(opts_with({
      {"enabled", rclcpp::ParameterValue(false)},
      {"rate_hz", rclcpp::ParameterValue(50.0)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("mock_seeker_off_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  std::optional<cuas_msgs::msg::SeekerMeasurement> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(seeker);
  exec.add_node(helper);
  ASSERT_TRUE(wait_for(
      exec, [&] { return last.has_value(); }, 2s, [] {}));
  EXPECT_FALSE(last->locked);
  EXPECT_EQ(last->associated_track_id, 0u);
}

TEST_F(MockSeekerVirtual, BirdClassPassthroughStillLocksGeometry) {
  auto seeker = std::make_shared<cuas_seeker::MockSeekerNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"classification", rclcpp::ParameterValue(static_cast<int64_t>(2))},
  }));
  auto helper = std::make_shared<rclcpp::Node>("mock_seeker_bird_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  auto pub_own = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);
  auto pub_tgt = helper->create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  std::optional<cuas_msgs::msg::SeekerMeasurement> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, [&](const cuas_msgs::msg::SeekerMeasurement& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(seeker);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_own->publish(pose(*helper, 0.0, 0.0, -5.0));
    pub_tgt->publish(pose(*helper, 15.0, 0.0, -5.0));
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->locked; }, 2s, pulse));
  EXPECT_EQ(last->classification, 2u);
  EXPECT_EQ(last->backend, "mock");
}
