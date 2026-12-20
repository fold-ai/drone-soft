#include "cuas_px4_adapter/canister_node.hpp"

#include <algorithm>
#include <chrono>

namespace cuas_px4_adapter {

CanisterNode::CanisterNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("canister_node", options) {
  declare_parameter("t_init_s", 0.35);
  declare_parameter("t_hatch_s", 0.25);
  declare_parameter("t_eject_s", 0.40);
  declare_parameter("eject_vd_mps", -18.0);
  declare_parameter("rate_hz", 20.0);

  cuas::CanisterConfig cfg;
  cfg.t_init_s = get_parameter("t_init_s").as_double();
  cfg.t_hatch_s = get_parameter("t_hatch_s").as_double();
  cfg.t_eject_s = get_parameter("t_eject_s").as_double();
  cfg.eject_vd_mps = get_parameter("eject_vd_mps").as_double();
  machine_ = cuas::CanisterMachine(cfg);

  const auto qos_rel = rclcpp::QoS(10).reliable();
  const auto qos_latch = rclcpp::QoS(1).reliable().transient_local();
  sub_st_ = create_subscription<cuas_msgs::msg::GroundStationStatus>(
      "/cuas/ground/status", qos_rel, std::bind(&CanisterNode::on_status, this, std::placeholders::_1));
  sub_op_ = create_subscription<cuas_msgs::msg::OperatorCommand>(
      "/cuas/ground/operator_command", qos_rel,
      std::bind(&CanisterNode::on_operator, this, std::placeholders::_1));
  pub_ = create_publisher<cuas_msgs::msg::CanisterStatus>("/cuas/canister/status", qos_latch);

  const double rate = std::max(5.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&CanisterNode::tick, this));
  RCLCPP_INFO(get_logger(),
              "canister SIL: stowed → GPS/att init → HITL ARM hatch → vertical eject → offboard "
              "(NET/INERT, no EMP/HPM)");
}

void CanisterNode::on_status(const cuas_msgs::msg::GroundStationStatus::SharedPtr msg) {
  designated_ = msg->designated;
  deadman_ok_ = msg->deadman_ok;
  arm_requested_ = msg->arm_requested;
  abort_latched_ = msg->abort_latched;
  inhibit_ = msg->inhibit_latched || msg->inhibit_people || msg->inhibit_ground;
}

void CanisterNode::on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg) {
  if (msg->command == 3 || msg->command == 8) {
    operator_abort_ = true;
  }
  if (msg->command == 2) {
    arm_requested_ = true;
  }
  if (msg->command == 9) {
    machine_.reset();
    operator_abort_ = false;
    abort_latched_ = false;
    designated_ = false;
    deadman_ok_ = false;
    arm_requested_ = false;
    inhibit_ = false;
    RCLCPP_INFO(get_logger(), "SIL reset: canister STOWED");
  }
}

void CanisterNode::tick() {
  cuas::CanisterInput in;
  in.t_s = now().seconds();
  in.designated = designated_;
  in.deadman_ok = deadman_ok_;
  in.arm_requested = arm_requested_;
  in.abort_latched = abort_latched_;
  in.operator_abort = operator_abort_;
  in.inhibit = inhibit_;
  publish_status(machine_.step(in));
}

void CanisterNode::publish_status(const cuas::CanisterOutput& o) {
  cuas_msgs::msg::CanisterStatus m;
  m.header.stamp = now();
  m.phase = static_cast<uint8_t>(o.phase);
  m.phase_name = cuas::canister_phase_name(o.phase);
  m.gps_ok = o.gps_ok;
  m.att_ok = o.att_ok;
  m.hatch_open = o.hatch_open;
  m.airborne = o.airborne;
  m.launch_permitted = o.launch_permitted;
  m.eject_vd_mps = static_cast<float>(o.eject_vd_mps);
  m.reason = o.reason;
  m.legal_banner = "NET/INERT — no EMP/HPM";
  pub_->publish(m);
}

}  // namespace cuas_px4_adapter
