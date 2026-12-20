#include "cuas_px4_adapter/offboard_sink.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace cuas_px4_adapter {

OffboardSink::OffboardSink(const rclcpp::NodeOptions& options)
    : rclcpp::Node("px4_offboard_sink", options) {
  declare_parameter("rate_hz", 50.0);          // setpoints ~50 Hz
  declare_parameter("heartbeat_hz", 10.0);     // OffboardControlMode analog
  declare_parameter("v_max_mps", 166.66666666666666);  // 600 km/h, m/s
  declare_parameter("a_max_mps2", 25.0);
  declare_parameter("tau_v_s", 0.4);
  declare_parameter("start_n", 0.0);
  declare_parameter("start_e", 0.0);
  declare_parameter("start_d", -5.0);
  declare_parameter("canister_enabled", false);
  declare_parameter("eject_vd_mps", -18.0);

  v_max_ = get_parameter("v_max_mps").as_double();
  a_max_ = get_parameter("a_max_mps2").as_double();
  tau_ = get_parameter("tau_v_s").as_double();
  canister_enabled_ = get_parameter("canister_enabled").as_bool();
  eject_vd_mps_ = get_parameter("eject_vd_mps").as_double();
  dyn_.state.p = {get_parameter("start_n").as_double(), get_parameter("start_e").as_double(),
                  get_parameter("start_d").as_double()};

  const auto qos = rclcpp::QoS(20).best_effort();
  sub_ = create_subscription<cuas_msgs::msg::OffboardSetpoint>(
      "/cuas/onboard/offboard_setpoint", qos,
      std::bind(&OffboardSink::on_setpoint, this, std::placeholders::_1));
  if (canister_enabled_) {
    const auto qos_latch = rclcpp::QoS(1).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_latch,
        std::bind(&OffboardSink::on_canister, this, std::placeholders::_1));
  }
  pub_ = create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);

  const double rate = std::max(20.0, get_parameter("rate_hz").as_double());
  dt_ = 1.0 / rate;
  timer_ = create_wall_timer(std::chrono::duration<double>(dt_), std::bind(&OffboardSink::tick, this));
}

void OffboardSink::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_phase_ = msg->phase;
  if (msg->eject_vd_mps != 0.f) {
    eject_vd_mps_ = msg->eject_vd_mps;
  }
}

void OffboardSink::on_setpoint(const cuas_msgs::msg::OffboardSetpoint::SharedPtr msg) {
  // Contract: uXRCE-DDS TrajectorySetpoint. Mid-course p+v+accel FF; terminal accel-only (NaN p/v).
  // Recapture: accel + yaw (strapdown body-point). Not ArduPilot GUIDED IBVS (image_homing).
  accel_only_ = msg->acceleration_valid && !msg->position_valid && !msg->velocity_valid;
  if (msg->velocity_valid && std::isfinite(msg->velocity[0])) {
    v_cmd_ = {msg->velocity[0], msg->velocity[1], msg->velocity[2]};
    have_cmd_ = true;
  }
  if (msg->acceleration_valid && std::isfinite(msg->acceleration[0])) {
    a_ff_ = {msg->acceleration[0], msg->acceleration[1], msg->acceleration[2]};
    have_cmd_ = true;
  }
  if (std::isfinite(msg->yaw)) {
    yaw_cmd_ = msg->yaw;
  }
}

void OffboardSink::tick() {
  const bool stowed = canister_enabled_ && canister_phase_ < 4;  // before EJECT
  const bool ejecting = canister_enabled_ && canister_phase_ == 4;
  const bool airborne = !canister_enabled_ || canister_phase_ >= 5;
  if (stowed) {
    dyn_.state.v = {0.0, 0.0, 0.0};
    dyn_.state.a = {0.0, 0.0, 0.0};
    have_cmd_ = false;
  } else if (ejecting) {
    const cuas::Vec3 v_eject{0.0, 0.0, eject_vd_mps_};
    dyn_.step(dt_, v_eject, cuas::Vec3::Zero(), tau_, v_max_, a_max_, yaw_cmd_);
  } else if (airborne && have_cmd_) {
    if (accel_only_) {
      cuas::Vec3 v_des = dyn_.state.v + a_ff_ * dt_;
      dyn_.step(dt_, v_des, a_ff_, tau_, v_max_, a_max_, yaw_cmd_);
    } else {
      dyn_.step(dt_, v_cmd_, a_ff_, tau_, v_max_, a_max_, yaw_cmd_);
    }
  }

  cuas_msgs::msg::OwnshipState o;
  o.header.stamp = now();
  o.state.position = {dyn_.state.p.x(), dyn_.state.p.y(), dyn_.state.p.z()};
  o.state.velocity = {dyn_.state.v.x(), dyn_.state.v.y(), dyn_.state.v.z()};
  o.state.acceleration = {dyn_.state.a.x(), dyn_.state.a.y(), dyn_.state.a.z()};
  o.state.acceleration_valid = dyn_.state.accel_valid;
  o.yaw = dyn_.yaw;
  o.q = {std::cos(0.5 * dyn_.yaw), 0.0, 0.0, std::sin(0.5 * dyn_.yaw)};
  o.offboard_active = airborne && have_cmd_;
  o.frame = 0;
  pub_->publish(o);
}

}  // namespace cuas_px4_adapter
