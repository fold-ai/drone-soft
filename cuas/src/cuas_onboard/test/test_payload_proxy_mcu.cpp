#include "cuas_core/mcu_inhibit.hpp"
#include "cuas_core/mcu_inhibit_socket.hpp"
#include "cuas_onboard/payload_proxy.hpp"

#include "cuas_msgs/msg/effector_command.hpp"
#include "cuas_msgs/msg/effector_status.hpp"

#include <chrono>
#include <gtest/gtest.h>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

class PayloadProxyMcuTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static cuas::McuInhibitOutput clear_enable() {
    cuas::McuInhibitInput in;
    in.t_s = 1.0;
    in.sample_valid = true;
    in.last_sample_t_s = 1.0;
    in.site_clear = true;
    return cuas::evaluate_mcu_inhibit(in);
  }

  static cuas_msgs::msg::EffectorCommand fire_cmd(rclcpp::Node& n) {
    cuas_msgs::msg::EffectorCommand c;
    c.header.stamp = n.now();
    c.arm = true;
    c.fire = true;
    c.abort = false;
    c.inhibit_people = false;
    c.inhibit_ground = false;
    c.inhibit_crowd = false;
    return c;
  }
};

TEST_F(PayloadProxyMcuTest, NoMcuFailClosed) {
  const auto path = cuas::unique_mcu_socket_path();
  auto proxy = std::make_shared<cuas_onboard::PayloadProxy>(
      rclcpp::NodeOptions().append_parameter_override("mcu_socket_path", path));
  auto helper = std::make_shared<rclcpp::Node>("proxy_helper_nomcu");
  auto pub = helper->create_publisher<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable());
  std::vector<cuas_msgs::msg::EffectorStatus> sts;
  auto sub = helper->create_subscription<cuas_msgs::msg::EffectorStatus>(
      "/cuas/payload/status", rclcpp::QoS(10).reliable(),
      [&](const cuas_msgs::msg::EffectorStatus& m) { sts.push_back(m); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(proxy);
  exec.add_node(helper);
  pub->publish(fire_cmd(*helper));
  auto deadline = std::chrono::steady_clock::now() + 2s;
  while (sts.empty() && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(sts.empty());
  EXPECT_FALSE(sts.back().fired);
  EXPECT_FALSE(sts.back().mcu_enable);
  EXPECT_TRUE(sts.back().safed);
}

TEST_F(PayloadProxyMcuTest, McuEnableAndSoftwareFire) {
  const auto path = cuas::unique_mcu_socket_path();
  cuas::McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));
  ASSERT_TRUE(clear_enable().enable);

  auto proxy = std::make_shared<cuas_onboard::PayloadProxy>(
      rclcpp::NodeOptions().append_parameter_override("mcu_socket_path", path));
  auto helper = std::make_shared<rclcpp::Node>("proxy_helper_ok");
  auto pub = helper->create_publisher<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable());
  std::vector<cuas_msgs::msg::EffectorStatus> sts;
  auto sub = helper->create_subscription<cuas_msgs::msg::EffectorStatus>(
      "/cuas/payload/status", rclcpp::QoS(10).reliable(),
      [&](const cuas_msgs::msg::EffectorStatus& m) { sts.push_back(m); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(proxy);
  exec.add_node(helper);

  auto deadline = std::chrono::steady_clock::now() + 2s;
  uint32_t seq = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, clear_enable()));
    std::this_thread::sleep_for(5ms);
  }
  sts.clear();
  pub->publish(fire_cmd(*helper));
  deadline = std::chrono::steady_clock::now() + 2s;
  while ((sts.empty() || !sts.back().fired) && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, clear_enable()));
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(sts.empty());
  EXPECT_TRUE(sts.back().mcu_enable);
  EXPECT_TRUE(sts.back().fired);
}

TEST_F(PayloadProxyMcuTest, McuPeopleBlocksSoftwareFire) {
  const auto path = cuas::unique_mcu_socket_path();
  cuas::McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));

  auto proxy = std::make_shared<cuas_onboard::PayloadProxy>(
      rclcpp::NodeOptions().append_parameter_override("mcu_socket_path", path));
  auto helper = std::make_shared<rclcpp::Node>("proxy_helper_people");
  auto pub = helper->create_publisher<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable());
  std::vector<cuas_msgs::msg::EffectorStatus> sts;
  auto sub = helper->create_subscription<cuas_msgs::msg::EffectorStatus>(
      "/cuas/payload/status", rclcpp::QoS(10).reliable(),
      [&](const cuas_msgs::msg::EffectorStatus& m) { sts.push_back(m); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(proxy);
  exec.add_node(helper);

  cuas::McuInhibitInput people;
  people.t_s = 1.0;
  people.sample_valid = true;
  people.last_sample_t_s = 1.0;
  people.site_clear = true;
  people.inhibit_people = true;
  const auto blocked = cuas::evaluate_mcu_inhibit(people);
  ASSERT_FALSE(blocked.enable);

  auto deadline = std::chrono::steady_clock::now() + 2s;
  uint32_t seq = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, blocked));
    std::this_thread::sleep_for(5ms);
  }
  sts.clear();
  pub->publish(fire_cmd(*helper));
  deadline = std::chrono::steady_clock::now() + 1s;
  while (sts.empty() && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, blocked));
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(sts.empty());
  EXPECT_FALSE(sts.back().fired);
  EXPECT_FALSE(sts.back().mcu_enable);
}

TEST_F(PayloadProxyMcuTest, SoftwarePeopleBlocksEvenIfMcuEnable) {
  const auto path = cuas::unique_mcu_socket_path();
  cuas::McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));

  auto proxy = std::make_shared<cuas_onboard::PayloadProxy>(
      rclcpp::NodeOptions().append_parameter_override("mcu_socket_path", path));
  auto helper = std::make_shared<rclcpp::Node>("proxy_helper_sw_people");
  auto pub = helper->create_publisher<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable());
  std::vector<cuas_msgs::msg::EffectorStatus> sts;
  auto sub = helper->create_subscription<cuas_msgs::msg::EffectorStatus>(
      "/cuas/payload/status", rclcpp::QoS(10).reliable(),
      [&](const cuas_msgs::msg::EffectorStatus& m) { sts.push_back(m); });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(proxy);
  exec.add_node(helper);

  auto deadline = std::chrono::steady_clock::now() + 2s;
  uint32_t seq = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, clear_enable()));
    std::this_thread::sleep_for(5ms);
  }
  auto cmd = fire_cmd(*helper);
  cmd.inhibit_people = true;
  sts.clear();
  pub->publish(cmd);
  deadline = std::chrono::steady_clock::now() + 1s;
  while (sts.empty() && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    server.send_status(cuas::pack_mcu_status(++seq, clear_enable()));
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(sts.empty());
  EXPECT_FALSE(sts.back().fired);
  EXPECT_TRUE(sts.back().safed);
}
