#pragma once

#include "cuas_core/point_mass.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/offboard_setpoint.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"

#include <limits>
#include <rclcpp/rclcpp.hpp>

namespace cuas_px4_adapter {

/// SIL sink: point-mass from OffboardSetpoint.
/// Flight: replace with uXRCE-DDS (px4_msgs TrajectorySetpoint), not MAVROS.
/// Terminal: acceleration-only (NaN p/v). Heartbeat ~10 Hz, setpoints ~50 Hz.
/// Do not send ArduPlane GUIDED attitude from image_homing.cpp.
class OffboardSink : public rclcpp::Node {
 public:
  explicit OffboardSink(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_setpoint(const cuas_msgs::msg::OffboardSetpoint::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void tick();

  cuas::PointMass3Dof dyn_;
  cuas::Vec3 v_cmd_ = cuas::Vec3::Zero();
  cuas::Vec3 a_ff_ = cuas::Vec3::Zero();
  double yaw_cmd_ = std::numeric_limits<double>::quiet_NaN();
  bool have_cmd_ = false;
  bool accel_only_ = false;
  double v_max_ = 30.0;
  double a_max_ = 25.0;
  double tau_ = 0.4;
  double dt_ = 0.02;
  bool canister_enabled_{false};
  uint8_t canister_phase_{0};
  double eject_vd_mps_{-18.0};

  rclcpp::Subscription<cuas_msgs::msg::OffboardSetpoint>::SharedPtr sub_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Publisher<cuas_msgs::msg::OwnshipState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_px4_adapter
