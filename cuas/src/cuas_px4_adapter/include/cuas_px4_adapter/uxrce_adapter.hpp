#pragma once

#include "cuas_px4_adapter/offboard_map.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/offboard_setpoint.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"

#include <rclcpp/rclcpp.hpp>

namespace cuas_px4_adapter {

/// Companion → PX4 via uXRCE-DDS (`px4_msgs`), not MAVROS.
/// Heartbeat OffboardControlMode ~10 Hz; TrajectorySetpoint ~50 Hz.
/// SIL: pair with px4_sitl_mock. SITL: MicroXRCEAgent udp4 -p 8888 + gz_x500_mono_cam.
class UxrceAdapter : public rclcpp::Node {
 public:
  explicit UxrceAdapter(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  void on_setpoint(const cuas_msgs::msg::OffboardSetpoint::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void on_local_pos(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);
  void on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void setpoint_tick();
  void heartbeat_tick();
  void publish_ownship();
  void send_vehicle_command(uint16_t command, float p1 = 0.f, float p2 = 0.f);
  uint64_t now_us() const;
  bool airborne() const;
  bool setpoint_fresh() const;

  MappedOffboard last_;
  px4_msgs::msg::VehicleLocalPosition local_{};
  px4_msgs::msg::VehicleAttitude att_{};
  px4_msgs::msg::VehicleStatus status_{};
  bool have_local_{false};
  bool have_att_{false};
  bool have_status_{false};
  bool have_cmd_{false};
  bool watchdog_tripped_{false};
  bool canister_enabled_{false};
  uint8_t canister_phase_{0};
  double setpoint_timeout_s_{0.5};
  rclcpp::Time last_setpoint_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<cuas_msgs::msg::OffboardSetpoint>::SharedPtr sub_sp_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_local_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr sub_att_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_status_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_traj_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_cmd_;
  rclcpp::Publisher<cuas_msgs::msg::OwnshipState>::SharedPtr pub_own_;
  rclcpp::TimerBase::SharedPtr timer_sp_;
  rclcpp::TimerBase::SharedPtr timer_hb_;
};

}  // namespace cuas_px4_adapter
