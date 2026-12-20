#include "cuas_px4_adapter/canister_node.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/ground_station_status.hpp"
#include "cuas_msgs/msg/operator_command.hpp"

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

cuas_msgs::msg::GroundStationStatus gs(const rclcpp::Node& n, bool designated, bool deadman, bool arm,
                                       bool abort = false, bool inhibit = false) {
  cuas_msgs::msg::GroundStationStatus s;
  s.header.stamp = n.now();
  s.designated = designated;
  s.deadman_ok = deadman;
  s.arm_requested = arm;
  s.abort_latched = abort;
  s.inhibit_latched = inhibit;
  s.legal_banner = "NET/INERT — no EMP/HPM";
  return s;
}

}  // namespace

class CanisterNodeVirtual : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(CanisterNodeVirtual, InitThenReadyWithoutArm) {
  auto node = std::make_shared<cuas_px4_adapter::CanisterNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"t_init_s", rclcpp::ParameterValue(0.08)},
      {"t_hatch_s", rclcpp::ParameterValue(0.08)},
      {"t_eject_s", rclcpp::ParameterValue(0.08)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("can_ready_helper", opts_with({}));
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  std::optional<cuas_msgs::msg::CanisterStatus> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::CanisterStatus>(
      "/cuas/canister/status", latch, [&](const cuas_msgs::msg::CanisterStatus& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(helper);
  ASSERT_TRUE(wait_for(
      exec, [&] { return last && last->phase == 2; }, 2s, [] {}));  // READY
  EXPECT_EQ(last->phase_name, "READY");
  EXPECT_TRUE(last->gps_ok);
  EXPECT_TRUE(last->att_ok);
  EXPECT_FALSE(last->hatch_open);
  EXPECT_FALSE(last->airborne);
  EXPECT_EQ(last->legal_banner, "NET/INERT — no EMP/HPM");
}

TEST_F(CanisterNodeVirtual, DesignateDeadmanArmGoesAirborne) {
  auto node = std::make_shared<cuas_px4_adapter::CanisterNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"t_init_s", rclcpp::ParameterValue(0.05)},
      {"t_hatch_s", rclcpp::ParameterValue(0.05)},
      {"t_eject_s", rclcpp::ParameterValue(0.05)},
      {"eject_vd_mps", rclcpp::ParameterValue(-18.0)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("can_air_helper", opts_with({}));
  const auto rel = rclcpp::QoS(10).reliable();
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  auto pub = helper->create_publisher<cuas_msgs::msg::GroundStationStatus>("/cuas/ground/status", rel);
  std::optional<cuas_msgs::msg::CanisterStatus> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::CanisterStatus>(
      "/cuas/canister/status", latch, [&](const cuas_msgs::msg::CanisterStatus& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(helper);
  auto pulse = [&] { pub->publish(gs(*helper, true, true, true)); };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->phase == 5; }, 3s, pulse));
  EXPECT_EQ(last->phase_name, "AIRBORNE");
  EXPECT_TRUE(last->airborne);
  EXPECT_TRUE(last->hatch_open);
  EXPECT_TRUE(last->launch_permitted);
  EXPECT_EQ(last->legal_banner, "NET/INERT — no EMP/HPM");
}

TEST_F(CanisterNodeVirtual, OperatorAbortLatches) {
  auto node = std::make_shared<cuas_px4_adapter::CanisterNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"t_init_s", rclcpp::ParameterValue(0.02)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("can_abort_helper", opts_with({}));
  const auto rel = rclcpp::QoS(10).reliable();
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  auto pub_gs = helper->create_publisher<cuas_msgs::msg::GroundStationStatus>("/cuas/ground/status", rel);
  auto pub_op = helper->create_publisher<cuas_msgs::msg::OperatorCommand>("/cuas/ground/operator_command", rel);
  std::optional<cuas_msgs::msg::CanisterStatus> last;
  auto sub = helper->create_subscription<cuas_msgs::msg::CanisterStatus>(
      "/cuas/canister/status", latch, [&](const cuas_msgs::msg::CanisterStatus& m) { last = m; });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(helper);
  auto pulse = [&] {
    pub_gs->publish(gs(*helper, true, true, true));
    cuas_msgs::msg::OperatorCommand cmd;
    cmd.header.stamp = helper->now();
    cmd.command = 3;  // abort
    pub_op->publish(cmd);
  };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->phase == 6; }, 2s, pulse));
  EXPECT_EQ(last->phase_name, "ABORT");
  EXPECT_FALSE(last->airborne);
}

TEST_F(CanisterNodeVirtual, InhibitBlocksHatch) {
  auto node = std::make_shared<cuas_px4_adapter::CanisterNode>(opts_with({
      {"rate_hz", rclcpp::ParameterValue(40.0)},
      {"t_init_s", rclcpp::ParameterValue(0.05)},
  }));
  auto helper = std::make_shared<rclcpp::Node>("can_inh_helper", opts_with({}));
  const auto rel = rclcpp::QoS(10).reliable();
  const auto latch = rclcpp::QoS(1).reliable().transient_local();
  auto pub = helper->create_publisher<cuas_msgs::msg::GroundStationStatus>("/cuas/ground/status", rel);
  std::optional<cuas_msgs::msg::CanisterStatus> last;
  int hatch = 0;
  auto sub = helper->create_subscription<cuas_msgs::msg::CanisterStatus>(
      "/cuas/canister/status", latch, [&](const cuas_msgs::msg::CanisterStatus& m) {
        last = m;
        if (m.phase >= 3 && m.phase != 6) {
          ++hatch;
        }
      });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(helper);
  auto pulse = [&] { pub->publish(gs(*helper, true, true, true, false, true)); };
  ASSERT_TRUE(wait_for(exec, [&] { return last && last->phase == 2; }, 2s, pulse));
  std::this_thread::sleep_for(250ms);
  exec.spin_some();
  EXPECT_EQ(last->phase, 2u);
  EXPECT_EQ(hatch, 0);
  EXPECT_FALSE(last->launch_permitted);
}
