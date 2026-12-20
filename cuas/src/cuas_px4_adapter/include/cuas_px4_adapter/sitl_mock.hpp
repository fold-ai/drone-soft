#pragma once

#include "cuas_core/point_mass.hpp"

#include "cuas_msgs/msg/canister_status.hpp"

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_px4_adapter {

/// Virtual PX4 SITL: same /fmu/in and /fmu/out topics MicroXRCEAgent exposes.
/// Point-mass X500 mule. Not a 10 km tailsitter. No EMP/HPM.
class SitlMock : public rclcpp::Node {
 public:
  explicit SitlMock(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_mode(const px4_msgs::msg::OffboardControlMode::SharedPtr msg);
  void on_traj(const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg);
  void on_cmd(const px4_msgs::msg::VehicleCommand::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void tick();
  void publish_state();
  uint64_t now_us() const;

  cuas::PointMass3Dof dyn_;
  px4_msgs::msg::OffboardControlMode mode_{};
  px4_msgs::msg::TrajectorySetpoint traj_{};
  bool have_mode_{false};
  bool have_traj_{false};
  bool armed_{false};
  bool offboard_{false};
  bool rtl_{false};
  bool canister_enabled_{false};
  uint8_t canister_phase_{0};
  double eject_vd_mps_{-18.0};
  double v_max_ = 30.0;
  double a_max_ = 25.0;
  double tau_ = 0.4;
  double dt_ = 0.02;
  double of_loss_s_{0.5};
  rclcpp::Time last_mode_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<px4_msgs::msg::OffboardControlMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sub_traj_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr sub_cmd_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pub_local_;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitude>::SharedPtr pub_att_;
  rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr pub_status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_px4_adapter
