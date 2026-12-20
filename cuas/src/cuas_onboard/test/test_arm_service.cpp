#include "cuas_onboard/onboard_node.hpp"

#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/srv/request_arm_takeoff.hpp"

#include <chrono>
#include <gtest/gtest.h>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

using namespace std::chrono_literals;

class ArmServiceTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ArmServiceTest, RejectThenAcceptAfterDesignation) {
  auto onboard = std::make_shared<cuas_onboard::OnboardNode>();
  auto helper = std::make_shared<rclcpp::Node>("arm_helper");
  auto pub = helper->create_publisher<cuas_msgs::msg::TargetDesignation>(
      "/cuas/ground/target_designation", rclcpp::QoS(1).reliable().transient_local());
  auto cli = helper->create_client<cuas_msgs::srv::RequestArmTakeoff>(
      "/cuas/onboard/request_arm_takeoff");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(onboard);
  exec.add_node(helper);

  ASSERT_TRUE(cli->wait_for_service(2s));

  auto req = std::make_shared<cuas_msgs::srv::RequestArmTakeoff::Request>();
  req->track_id = 42;
  auto fut = cli->async_send_request(req);
  auto deadline = std::chrono::steady_clock::now() + 2s;
  while (fut.wait_for(0s) != std::future_status::ready &&
         std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
  }
  ASSERT_EQ(fut.wait_for(0s), std::future_status::ready);
  EXPECT_FALSE(fut.get()->accepted);

  cuas_msgs::msg::TargetDesignation d;
  d.header.stamp = helper->now();
  d.track_id = 42;
  d.designated_at = d.header.stamp;
  d.frame = 0;
  d.last_state.position = {100.0, 0.0, -20.0};
  d.last_state.velocity = {-10.0, 0.0, 0.0};
  for (int i = 0; i < 6; ++i) {
    d.covariance[static_cast<size_t>(i * 6 + i)] = 1.0;
  }
  d.classification = 1;
  d.engage_authorized = true;
  d.designation_seq = 1;
  pub->publish(d);
  for (int i = 0; i < 20; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  auto req2 = std::make_shared<cuas_msgs::srv::RequestArmTakeoff::Request>();
  req2->track_id = 42;
  auto fut2 = cli->async_send_request(req2);
  deadline = std::chrono::steady_clock::now() + 2s;
  while (fut2.wait_for(0s) != std::future_status::ready &&
         std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
  }
  ASSERT_EQ(fut2.wait_for(0s), std::future_status::ready);
  EXPECT_TRUE(fut2.get()->accepted);
}
