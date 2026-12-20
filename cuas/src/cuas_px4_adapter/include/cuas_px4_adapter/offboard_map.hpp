#pragma once

#include "cuas_msgs/msg/offboard_setpoint.hpp"

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"

namespace cuas_px4_adapter {

/// ICD → PX4 uXRCE-DDS TrajectorySetpoint + OffboardControlMode (NED).
/// Mid-course: position flag with finite p/v/a (a is feedforward).
/// Terminal: acceleration flag, position/velocity NaN.
/// Frame 0 = NED passthrough; frame 2 = ENU→NED; frame 1 (ECEF) is rejected.
struct MappedOffboard {
  px4_msgs::msg::OffboardControlMode mode;
  px4_msgs::msg::TrajectorySetpoint sp;
  bool ok = false;
  const char* reason = "";
};

MappedOffboard map_offboard_setpoint(const cuas_msgs::msg::OffboardSetpoint& in,
                                     uint64_t timestamp_us);

}  // namespace cuas_px4_adapter
