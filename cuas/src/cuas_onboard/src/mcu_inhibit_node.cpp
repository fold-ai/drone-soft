#include "cuas_onboard/mcu_inhibit_node.hpp"

#include "cuas_core/mcu_inhibit.hpp"

#include <algorithm>
#include <chrono>

namespace cuas_onboard {

McuInhibitNode::McuInhibitNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("mcu_inhibit", options) {
  declare_parameter("socket_path", std::string("/tmp/cuas_mcu_inhibit.sock"));
  declare_parameter("watchdog_s", 0.10);
  declare_parameter("rate_hz", 50.0);
  const auto path = get_parameter("socket_path").as_string();
  cfg_.watchdog_s = get_parameter("watchdog_s").as_double();
  if (!server_.listen(path)) {
    RCLCPP_ERROR(get_logger(), "MCU inhibit socket listen failed on %s (fail-closed)", path.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "SIL MCU inhibit UART on %s (people/ground/abort, fail-closed)",
                path.c_str());
  }

  const auto qos_rel = rclcpp::QoS(10).reliable();
  sub_inh_ = create_subscription<cuas_msgs::msg::SafetyInhibits>(
      "/cuas/ground/safety_inhibits", qos_rel,
      std::bind(&McuInhibitNode::on_inhibits, this, std::placeholders::_1));
  sub_op_ = create_subscription<cuas_msgs::msg::OperatorCommand>(
      "/cuas/ground/operator_command", qos_rel,
      std::bind(&McuInhibitNode::on_operator, this, std::placeholders::_1));
  pub_ = create_publisher<cuas_msgs::msg::EffectorStatus>("/cuas/mcu/status", qos_rel);

  const double rate = std::max(10.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&McuInhibitNode::tick, this));
}

void McuInhibitNode::on_inhibits(const cuas_msgs::msg::SafetyInhibits::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mu_);
  sense_.sample_valid = true;
  sense_.last_sample_t_s = now().seconds();
  sense_.inhibit_people = msg->inhibit_people;
  sense_.inhibit_ground = msg->inhibit_ground;
  sense_.site_clear = msg->site_clear;
}

void McuInhibitNode::on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mu_);
  switch (msg->command) {
    case 3:  // abort
    case 8:  // RTB
      abort_latched_ = true;
      break;
    case 4:  // inhibit (cleared by command 5; abort stays latched)
      sense_.inhibit_people = true;
      break;
    case 5:  // clear inhibit — never auto-clears abort
      sense_.inhibit_people = false;
      sense_.inhibit_ground = false;
      break;
    default:
      break;
  }
  sense_.abort = abort_latched_;
  sense_.sample_valid = true;
  sense_.last_sample_t_s = now().seconds();
}

void McuInhibitNode::tick() {
  cuas::McuInhibitInput in;
  {
    std::lock_guard<std::mutex> lock(mu_);
    in = sense_;
    in.t_s = now().seconds();
    in.abort = abort_latched_ || in.abort;
  }
  const auto out = cuas::evaluate_mcu_inhibit(in, cfg_);
  const auto frame = cuas::pack_mcu_status(++seq_, out);
  (void)server_.send_status(frame);

  cuas_msgs::msg::EffectorStatus st;
  st.header.stamp = now();
  st.armed = false;
  st.fired = false;
  st.safed = !out.enable;
  st.mcu_enable = out.enable;
  st.mcu_reason = cuas::mcu_reason_string(out.reason_bits);
  st.vendor_state = "sil_mcu;not_em";
  pub_->publish(st);
}

}  // namespace cuas_onboard
