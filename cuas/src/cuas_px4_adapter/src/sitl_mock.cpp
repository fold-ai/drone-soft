#include "cuas_px4_adapter/sitl_mock.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace cuas_px4_adapter {
namespace {
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
}  // namespace

SitlMock::SitlMock(const rclcpp::NodeOptions& options) : rclcpp::Node("px4_sitl_mock", options) {
  declare_parameter("rate_hz", 50.0);
  declare_parameter("v_max_mps", 166.66666666666666);  // 600 km/h, m/s
  declare_parameter("a_max_mps2", 25.0);
  declare_parameter("tau_v_s", 0.4);
  declare_parameter("start_n", 0.0);
  declare_parameter("start_e", 0.0);
  declare_parameter("start_d", -5.0);
  declare_parameter("canister_enabled", false);
  declare_parameter("eject_vd_mps", -18.0);
  declare_parameter("of_loss_s", 0.5);

  v_max_ = get_parameter("v_max_mps").as_double();
  a_max_ = get_parameter("a_max_mps2").as_double();
  tau_ = get_parameter("tau_v_s").as_double();
  canister_enabled_ = get_parameter("canister_enabled").as_bool();
  eject_vd_mps_ = get_parameter("eject_vd_mps").as_double();
  of_loss_s_ = get_parameter("of_loss_s").as_double();
  dyn_.state.p = {get_parameter("start_n").as_double(), get_parameter("start_e").as_double(),
                  get_parameter("start_d").as_double()};

  const auto qos = rclcpp::SensorDataQoS();
  sub_mode_ = create_subscription<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", qos,
      std::bind(&SitlMock::on_mode, this, std::placeholders::_1));
  sub_traj_ = create_subscription<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", qos, std::bind(&SitlMock::on_traj, this, std::placeholders::_1));
  sub_cmd_ = create_subscription<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", qos, std::bind(&SitlMock::on_cmd, this, std::placeholders::_1));
  if (canister_enabled_) {
    const auto qos_latch = rclcpp::QoS(1).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_latch,
        std::bind(&SitlMock::on_canister, this, std::placeholders::_1));
  }
  pub_local_ = create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", qos);
  pub_att_ = create_publisher<px4_msgs::msg::VehicleAttitude>("/fmu/out/vehicle_attitude", qos);
  pub_status_ = create_publisher<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status", qos);

  const double rate = std::max(20.0, get_parameter("rate_hz").as_double());
  dt_ = 1.0 / rate;
  timer_ = create_wall_timer(std::chrono::duration<double>(dt_), std::bind(&SitlMock::tick, this));
  publish_state();
  RCLCPP_INFO(get_logger(),
              "PX4 SITL mock (virtual uXRCE-DDS): gz_x500 mule topics on /fmu/*. "
              "NET/INERT — no EMP/HPM.");
}

uint64_t SitlMock::now_us() const { return static_cast<uint64_t>(now().nanoseconds() / 1000); }

void SitlMock::on_mode(const px4_msgs::msg::OffboardControlMode::SharedPtr msg) {
  mode_ = *msg;
  have_mode_ = true;
  last_mode_stamp_ = now();
}

void SitlMock::on_traj(const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg) {
  traj_ = *msg;
  have_traj_ = true;
}

void SitlMock::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_phase_ = msg->phase;
  if (msg->eject_vd_mps != 0.f) {
    eject_vd_mps_ = msg->eject_vd_mps;
  }
}

void SitlMock::on_cmd(const px4_msgs::msg::VehicleCommand::SharedPtr msg) {
  if (msg->command == VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM) {
    if (msg->param1 > 0.5f) {
      armed_ = true;
    } else {
      armed_ = false;
      offboard_ = false;
    }
  } else if (msg->command == VehicleCommand::VEHICLE_CMD_DO_SET_MODE &&
             std::fabs(msg->param2 - 6.f) < 0.1f) {
    if (have_mode_ && (now() - last_mode_stamp_).seconds() <= of_loss_s_) {
      offboard_ = true;
    }
  } else if (msg->command == VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH) {
    rtl_ = true;
    offboard_ = false;
  }
}

void SitlMock::tick() {
  if (have_mode_ && (now() - last_mode_stamp_).seconds() > of_loss_s_) {
    offboard_ = false;
  }

  const bool stowed = canister_enabled_ && canister_phase_ < 4;
  const bool ejecting = canister_enabled_ && canister_phase_ == 4;
  const bool can_fly = !canister_enabled_ || canister_phase_ >= 5;
  if (stowed) {
    dyn_.state.v = {0.0, 0.0, 0.0};
    dyn_.state.a = {0.0, 0.0, 0.0};
  } else if (ejecting) {
    dyn_.step(dt_, {0.0, 0.0, eject_vd_mps_}, cuas::Vec3::Zero(), tau_, v_max_, a_max_);
  } else if (can_fly && armed_ && offboard_ && have_traj_ && !rtl_) {
    const bool pos = std::isfinite(traj_.position[0]);
    const bool vel = std::isfinite(traj_.velocity[0]);
    const bool acc = std::isfinite(traj_.acceleration[0]);
    cuas::Vec3 v_cmd = dyn_.state.v;
    cuas::Vec3 a_ff = cuas::Vec3::Zero();
    if (acc) {
      a_ff = {traj_.acceleration[0], traj_.acceleration[1], traj_.acceleration[2]};
    }
    if (vel) {
      v_cmd = {traj_.velocity[0], traj_.velocity[1], traj_.velocity[2]};
    } else if (acc && !pos) {
      v_cmd = dyn_.state.v + a_ff * dt_;
    } else if (pos) {
      const cuas::Vec3 p_des{traj_.position[0], traj_.position[1], traj_.position[2]};
      v_cmd = (p_des - dyn_.state.p) / std::max(tau_, 0.2);
    }
    const double yaw = std::isfinite(traj_.yaw) ? static_cast<double>(traj_.yaw)
                                                : std::numeric_limits<double>::quiet_NaN();
    dyn_.step(dt_, v_cmd, a_ff, tau_, v_max_, a_max_, yaw);
  }
  publish_state();
}

void SitlMock::publish_state() {
  const uint64_t t = now_us();
  px4_msgs::msg::VehicleLocalPosition loc{};
  loc.timestamp = t;
  loc.timestamp_sample = t;
  loc.xy_valid = true;
  loc.z_valid = true;
  loc.v_xy_valid = true;
  loc.v_z_valid = true;
  loc.x = static_cast<float>(dyn_.state.p.x());
  loc.y = static_cast<float>(dyn_.state.p.y());
  loc.z = static_cast<float>(dyn_.state.p.z());
  loc.vx = static_cast<float>(dyn_.state.v.x());
  loc.vy = static_cast<float>(dyn_.state.v.y());
  loc.vz = static_cast<float>(dyn_.state.v.z());
  loc.ax = static_cast<float>(dyn_.state.a.x());
  loc.ay = static_cast<float>(dyn_.state.a.y());
  loc.az = static_cast<float>(dyn_.state.a.z());
  loc.heading = static_cast<float>(dyn_.yaw);
  loc.heading_good_for_control = true;
  loc.vxy_max = std::numeric_limits<float>::infinity();
  loc.vz_max = std::numeric_limits<float>::infinity();
  loc.hagl_min = 0.f;
  loc.hagl_max_z = std::numeric_limits<float>::infinity();
  loc.hagl_max_xy = std::numeric_limits<float>::infinity();
  pub_local_->publish(loc);

  px4_msgs::msg::VehicleAttitude att{};
  att.timestamp = t;
  att.timestamp_sample = t;
  const float hw = static_cast<float>(std::cos(0.5 * dyn_.yaw));
  const float hz = static_cast<float>(std::sin(0.5 * dyn_.yaw));
  att.q = {hw, 0.f, 0.f, hz};
  pub_att_->publish(att);

  px4_msgs::msg::VehicleStatus st{};
  st.timestamp = t;
  st.arming_state =
      armed_ ? VehicleStatus::ARMING_STATE_ARMED : VehicleStatus::ARMING_STATE_DISARMED;
  st.nav_state = rtl_ ? VehicleStatus::NAVIGATION_STATE_AUTO_RTL
                      : (offboard_ ? VehicleStatus::NAVIGATION_STATE_OFFBOARD
                                   : VehicleStatus::NAVIGATION_STATE_POSCTL);
  st.accepts_offboard_setpoints = offboard_;
  st.vehicle_type = VehicleStatus::VEHICLE_TYPE_ROTARY_WING;
  st.pre_flight_checks_pass = true;
  st.system_id = 1;
  st.component_id = 1;
  pub_status_->publish(st);
}

}  // namespace cuas_px4_adapter
