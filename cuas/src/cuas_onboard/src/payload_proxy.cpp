#include "cuas_onboard/payload_proxy.hpp"

#include "cuas_core/mcu_inhibit.hpp"

#include <chrono>

namespace cuas_onboard {

PayloadProxy::PayloadProxy(const rclcpp::NodeOptions& options)
    : rclcpp::Node("payload_proxy", options) {
  declare_parameter("mcu_socket_path", std::string("/tmp/cuas_mcu_inhibit.sock"));
  declare_parameter("mcu_watchdog_s", 0.10);
  mcu_socket_path_ = get_parameter("mcu_socket_path").as_string();
  mcu_watchdog_s_ = get_parameter("mcu_watchdog_s").as_double();

  sub_ = create_subscription<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable(),
      std::bind(&PayloadProxy::on_cmd, this, std::placeholders::_1));
  pub_ = create_publisher<cuas_msgs::msg::EffectorStatus>("/cuas/payload/status",
                                                         rclcpp::QoS(10).reliable());
  timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { poll_mcu(); });
  poll_mcu();
}

void PayloadProxy::poll_mcu() {
  if (!mcu_.connected()) {
    (void)mcu_.connect(mcu_socket_path_);
  }
  const auto st = mcu_.poll(now().seconds(), mcu_watchdog_s_);
  mcu_enable_ = st.enable;
  mcu_reason_ = cuas::mcu_reason_string(st.reason_bits);
  if (!mcu_enable_) {
    armed_ = false;
    safed_ = true;
  }
}

void PayloadProxy::publish_status() {
  cuas_msgs::msg::EffectorStatus st;
  st.header.stamp = now();
  st.armed = armed_;
  st.fired = fired_;
  st.safed = safed_;
  st.mcu_enable = mcu_enable_;
  st.mcu_reason = mcu_reason_;
  st.vendor_state = mcu_enable_ ? "stub;mcu_enable=1" : "stub;mcu_enable=0";
  pub_->publish(st);
}

void PayloadProxy::on_cmd(const cuas_msgs::msg::EffectorCommand::SharedPtr msg) {
  poll_mcu();
  // Software AND of two gates, then series AND with independent MCU ENABLE.
  // Person-class is fail-closed even on empty sites. Not a live EM weapon.
  cuas::PayloadAndInput in;
  in.abort = msg->abort;
  in.arm = msg->arm;
  in.fire = msg->fire;
  in.inhibit_people = msg->inhibit_people;
  in.inhibit_ground = msg->inhibit_ground;
  in.inhibit_crowd = msg->inhibit_crowd;
  in.mcu_enable = mcu_enable_;
  const auto gates = cuas::evaluate_payload_and(in);

  if (msg->abort || msg->inhibit_people || msg->inhibit_ground || !gates.mcu_gate) {
    armed_ = false;
    safed_ = true;
  } else if (gates.allow_arm) {
    armed_ = true;
    safed_ = false;
  }
  if (gates.allow_fire && armed_ && !safed_) {
    fired_ = true;
    armed_ = false;
    safed_ = true;
    RCLCPP_WARN(get_logger(), "stub fire latched (no effector internals); mcu_enable=1");
  }

  publish_status();
}

}  // namespace cuas_onboard
