#include "cuas_onboard/payload_proxy.hpp"

namespace cuas_onboard {

PayloadProxy::PayloadProxy(const rclcpp::NodeOptions& options)
    : rclcpp::Node("payload_proxy", options) {
  sub_ = create_subscription<cuas_msgs::msg::EffectorCommand>(
      "/cuas/onboard/effector_command", rclcpp::QoS(10).reliable(),
      std::bind(&PayloadProxy::on_cmd, this, std::placeholders::_1));
  pub_ = create_publisher<cuas_msgs::msg::EffectorStatus>("/cuas/payload/status",
                                                         rclcpp::QoS(10).reliable());
}

void PayloadProxy::on_cmd(const cuas_msgs::msg::EffectorCommand::SharedPtr msg) {
  // Software AND of two gates: flight containment (abort/geofence via abort) vs effector
  // (arm, people/ground inhibit). Person-class is fail-closed even on empty sites.
  const bool flight_gate = !msg->abort;
  const bool effector_gate = msg->arm && !msg->inhibit_people && !msg->inhibit_ground &&
                             !msg->inhibit_crowd;
  if (msg->abort || msg->inhibit_people || msg->inhibit_ground) {
    armed_ = false;
    safed_ = true;
  } else if (msg->arm && effector_gate) {
    armed_ = true;
    safed_ = false;
  }
  if (msg->fire && armed_ && !safed_ && flight_gate && effector_gate) {
    fired_ = true;
    armed_ = false;
    safed_ = true;
    RCLCPP_WARN(get_logger(), "stub fire latched (no effector internals)");
  }

  cuas_msgs::msg::EffectorStatus st;
  st.header.stamp = now();
  st.armed = armed_;
  st.fired = fired_;
  st.safed = safed_;
  st.vendor_state = "stub";
  pub_->publish(st);
}

}  // namespace cuas_onboard
