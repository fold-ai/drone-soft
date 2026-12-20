#include "cuas_px4_adapter/offboard_sink.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/offboard_setpoint.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <gtest/gtest.h>
#include <limits>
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

cuas_msgs::msg::OffboardSetpoint vel_n(const rclcpp::Node& n, double vn, double yaw = NAN) {
  cuas_msgs::msg::OffboardSetpoint s;
  s.header.stamp = n.now();
  s.velocity = {vn, 0.0, 0.0};
  s.velocity_valid = true;
  s.yaw = yaw;
  s.frame = 0;
  return s;
}

cuas_msgs::msg::OffboardSetpoint accel_n(const rclcpp::Node& n, double an) {
  cuas_msgs::msg::OffboardSetpoint s;
  s.header.stamp = n.now();
  s.acceleration = {an, 0.0, 0.0};
  s.acceleration_valid = true;
  s.position_valid = false;
  s.velocity_valid = false;
  s.yaw = std::numeric_limits<double>::quiet_NaN();
  s.frame = 0;
  return s;
}

}  // namespace

class OffboardSinkVirtual : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(OffboardSinkVirtual, PublishesStartNedPose) {
  auto sink = std::make_shared<cuas_px4_adapter::OffboardSink>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"start_n", rclcpp::ParameterValue(3.0)},
      {"start_e", rclcpp::ParameterValue(-1.5)},
      {"start_d", rclcpp::ParameterValue(-5.0)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("px4_start_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  std::optional<cuas_msgs::msg::OwnshipState> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, [&](const cuas_msgs::msg::OwnshipState& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(sink);
  exec.add_node(helper);
  ASSERT_TRUE(wait_for(exec, [&] { return last.has_value(); }, 2s, [] {}));
  EXPECT_NEAR(last->state.position[0], 3.0, 1e-6);
  EXPECT_NEAR(last->state.position[1], -1.5, 1e-6);
  EXPECT_NEAR(last->state.position[2], -5.0, 1e-6);
  EXPECT_FALSE(last->offboard_active);
  EXPECT_EQ(last->frame, 0u);
}

TEST_F(OffboardSinkVirtual, VelocitySetpointMovesNorth) {
  auto sink = std::make_shared<cuas_px4_adapter::OffboardSink>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"start_n", rclcpp::ParameterValue(0.0)},
      {"start_e", rclcpp::ParameterValue(0.0)},
      {"start_d", rclcpp::ParameterValue(-5.0)},
      {"tau_v_s", rclcpp::ParameterValue(0.2)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("px4_vel_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  auto pub = helper->create_publisher<cuas_msgs::msg::OffboardSetpoint>("/cuas/onboard/offboard_setpoint", qos);
  std::optional<cuas_msgs::msg::OwnshipState> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, [&](const cuas_msgs::msg::OwnshipState& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(sink);
  exec.add_node(helper);
  auto pulse = [&] { pub->publish(vel_n(*helper, 8.0, 0.0)); };
  ASSERT_TRUE(wait_for(
      exec, [&] { return last && last->offboard_active && last->state.position[0] > 0.4; }, 2s, pulse));
  EXPECT_GT(last->state.velocity[0], 2.0);
  EXPECT_NEAR(last->state.position[1], 0.0, 0.2);
}

TEST_F(OffboardSinkVirtual, AccelOnlyIncreasesNorthVelocity) {
  auto sink = std::make_shared<cuas_px4_adapter::OffboardSink>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"start_n", rclcpp::ParameterValue(0.0)},
      {"start_d", rclcpp::ParameterValue(-5.0)},
      {"a_max_mps2", rclcpp::ParameterValue(25.0)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("px4_accel_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  auto pub = helper->create_publisher<cuas_msgs::msg::OffboardSetpoint>("/cuas/onboard/offboard_setpoint", qos);
  std::optional<cuas_msgs::msg::OwnshipState> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, [&](const cuas_msgs::msg::OwnshipState& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(sink);
  exec.add_node(helper);
  auto pulse = [&] { pub->publish(accel_n(*helper, 10.0)); };
  ASSERT_TRUE(wait_for(
      exec, [&] { return last && last->offboard_active && last->state.velocity[0] > 1.5; }, 2s, pulse));
  EXPECT_GT(last->state.acceleration[0], 1.0);
}

TEST_F(OffboardSinkVirtual, CanisterStowedHoldsThenEjectThenOffboard) {
  auto sink = std::make_shared<cuas_px4_adapter::OffboardSink>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(50.0)},
      {"start_n", rclcpp::ParameterValue(1.0)},
      {"start_e", rclcpp::ParameterValue(0.0)},
      {"start_d", rclcpp::ParameterValue(0.20)},
      {"canister_enabled", rclcpp::ParameterValue(true)},
      {"eject_vd_mps", rclcpp::ParameterValue(-18.0)},
      {"tau_v_s", rclcpp::ParameterValue(0.2)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("px4_can_helper", opts_with({}));
  const auto qos = rclcpp::QoS(20).best_effort();
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  auto pub_sp = helper->create_publisher<cuas_msgs::msg::OffboardSetpoint>("/cuas/onboard/offboard_setpoint", qos);
  auto pub_can = helper->create_publisher<cuas_msgs::msg::CanisterStatus>("/cuas/canister/status", latch);
  std::optional<cuas_msgs::msg::OwnshipState> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, [&](const cuas_msgs::msg::OwnshipState& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(sink);
  exec.add_node(helper);

  auto stowed = [&] {
    cuas_msgs::msg::CanisterStatus c;
    c.header.stamp = helper->now();
    c.phase = 0;  // STOWED
    c.phase_name = "STOWED";
    pub_can->publish(c);
    pub_sp->publish(vel_n(*helper, 12.0));
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last.has_value(); }, 1s, stowed));
  const double n0 = last->state.position[0];
  const double d0 = last->state.position[2];
  ASSERT_TRUE(wait_for(
      exec, [&] { return last && std::abs(last->state.position[0] - n0) < 0.05; }, 400ms, stowed));
  EXPECT_NEAR(last->state.position[2], d0, 0.05);
  EXPECT_FALSE(last->offboard_active);

  auto eject = [&] {
    cuas_msgs::msg::CanisterStatus c;
    c.header.stamp = helper->now();
    c.phase = 4;
    c.phase_name = "EJECT";
    c.eject_vd_mps = -18.f;
    pub_can->publish(c);
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->state.position[2] < d0 - 0.15; }, 2s, eject));
  EXPECT_LT(last->state.velocity[2], -1.0);

  auto air = [&] {
    cuas_msgs::msg::CanisterStatus c;
    c.header.stamp = helper->now();
    c.phase = 5;
    c.phase_name = "AIRBORNE";
    c.airborne = true;
    pub_can->publish(c);
    pub_sp->publish(vel_n(*helper, 10.0, 0.4));
  };
  const double n_eject = last->state.position[0];
  ASSERT_TRUE(wait_for(
      exec, [&] { return last && last->offboard_active && last->state.position[0] > n_eject + 0.3; }, 2s,
      air));
}
