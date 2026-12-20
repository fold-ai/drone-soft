#include "cuas_px4_adapter/uxrce_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace cuas_px4_adapter {
namespace {
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
}  // namespace

UxrceAdapter::UxrceAdapter(const rclcpp::NodeOptions& options)
    : rclcpp::Node("px4_uxrce_adapter", options) {
  declare_parameter("rate_hz", 50.0);
  declare_parameter("heartbeat_hz", 10.0);
  declare_parameter("setpoint_timeout_s", 0.5);
  declare_parameter("canister_enabled", false);
  declare_parameter("auto_offboard_arm", true);

  canister_enabled_ = get_parameter("canister_enabled").as_bool();
  setpoint_timeout_s_ = get_parameter("setpoint_timeout_s").as_double();

  const auto qos = rclcpp::SensorDataQoS();
  sub_sp_ = create_subscription<cuas_msgs::msg::OffboardSetpoint>(
      "/cuas/onboard/offboard_setpoint", qos,
      std::bind(&UxrceAdapter::on_setpoint, this, std::placeholders::_1));
  if (canister_enabled_) {
    const auto qos_latch = rclcpp::QoS(1).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_latch,
        std::bind(&UxrceAdapter::on_canister, this, std::placeholders::_1));
  }
  sub_local_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", qos,
      std::bind(&UxrceAdapter::on_local_pos, this, std::placeholders::_1));
  sub_att_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
      "/fmu/out/vehicle_attitude", qos,
      std::bind(&UxrceAdapter::on_attitude, this, std::placeholders::_1));
  sub_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", qos,
      std::bind(&UxrceAdapter::on_status, this, std::placeholders::_1));

  pub_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", qos);
  pub_traj_ =
      create_publisher<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
  pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", qos);
  pub_own_ = create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/px4/ownship", qos);

  const double rate = std::max(20.0, get_parameter("rate_hz").as_double());
  const double hb = std::max(2.0, get_parameter("heartbeat_hz").as_double());
  timer_sp_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                std::bind(&UxrceAdapter::setpoint_tick, this));
  timer_hb_ = create_wall_timer(std::chrono::duration<double>(1.0 / hb),
                                std::bind(&UxrceAdapter::heartbeat_tick, this));
  RCLCPP_INFO(get_logger(),
              "uXRCE-DDS adapter: OffboardSetpoint → /fmu/in (not MAVROS). "
              "X500 mule SIL. NET/INERT — no EMP/HPM.");
}

uint64_t UxrceAdapter::now_us() const { return static_cast<uint64_t>(now().nanoseconds() / 1000); }

bool UxrceAdapter::airborne() const { return !canister_enabled_ || canister_phase_ >= 5; }

bool UxrceAdapter::setpoint_fresh() const {
  if (!have_cmd_) {
    return false;
  }
  return (now() - last_setpoint_stamp_).seconds() <= setpoint_timeout_s_;
}

void UxrceAdapter::on_setpoint(const cuas_msgs::msg::OffboardSetpoint::SharedPtr msg) {
  const auto mapped = map_offboard_setpoint(*msg, now_us());
  if (!mapped.ok) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "drop OffboardSetpoint: %s",
                         mapped.reason);
    return;
  }
  last_ = mapped;
  have_cmd_ = true;
  watchdog_tripped_ = false;
  last_setpoint_stamp_ = now();
}

void UxrceAdapter::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_phase_ = msg->phase;
}

void UxrceAdapter::on_local_pos(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  local_ = *msg;
  have_local_ = true;
  publish_ownship();
}

void UxrceAdapter::on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
  att_ = *msg;
  have_att_ = true;
}

void UxrceAdapter::on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  status_ = *msg;
  have_status_ = true;
}

void UxrceAdapter::send_vehicle_command(uint16_t command, float p1, float p2) {
  VehicleCommand cmd{};
  cmd.timestamp = now_us();
  cmd.param1 = p1;
  cmd.param2 = p2;
  cmd.command = command;
  cmd.target_system = 1;
  cmd.target_component = 1;
  cmd.source_system = 1;
  cmd.source_component = 1;
  cmd.from_external = true;
  pub_cmd_->publish(cmd);
}

void UxrceAdapter::setpoint_tick() {
  if (!airborne() || !setpoint_fresh() || watchdog_tripped_) {
    return;
  }
  last_.sp.timestamp = now_us();
  pub_traj_->publish(last_.sp);
}

void UxrceAdapter::heartbeat_tick() {
  if (have_cmd_ && !setpoint_fresh() && airborne() && !watchdog_tripped_) {
    watchdog_tripped_ = true;
    send_vehicle_command(VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
    RCLCPP_ERROR(get_logger(),
                 "OffboardSetpoint stale > %.2f s; stop /fmu/in trajectory and request RTL",
                 setpoint_timeout_s_);
    return;
  }
  if (!airborne() || watchdog_tripped_ || !have_cmd_) {
    return;
  }
  last_.mode.timestamp = now_us();
  pub_mode_->publish(last_.mode);

  if (!get_parameter("auto_offboard_arm").as_bool()) {
    return;
  }
  const bool armed =
      have_status_ && status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;
  const bool offboard =
      have_status_ && status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  if (!offboard) {
    send_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.f, 6.f);
  }
  if (!armed) {
    send_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f);
  }
}

void UxrceAdapter::publish_ownship() {
  if (!have_local_) {
    return;
  }
  cuas_msgs::msg::OwnshipState o;
  o.header.stamp = now();
  o.state.position = {local_.x, local_.y, local_.z};
  o.state.velocity = {local_.vx, local_.vy, local_.vz};
  o.state.acceleration = {local_.ax, local_.ay, local_.az};
  o.state.acceleration_valid = std::isfinite(local_.ax);
  o.yaw = local_.heading;
  if (have_att_ && att_.q.size() >= 4) {
    o.q = {att_.q[0], att_.q[1], att_.q[2], att_.q[3]};
  } else {
    const double h = 0.5 * static_cast<double>(local_.heading);
    o.q = {std::cos(h), 0.0, 0.0, std::sin(h)};
  }
  o.offboard_active = have_status_ &&
                      status_.arming_state == VehicleStatus::ARMING_STATE_ARMED &&
                      status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  o.frame = 0;
  pub_own_->publish(o);
}

}  // namespace cuas_px4_adapter
