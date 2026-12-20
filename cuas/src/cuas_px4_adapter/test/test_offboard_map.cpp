#include "cuas_px4_adapter/offboard_map.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>

using cuas_px4_adapter::map_offboard_setpoint;
using cuas_msgs::msg::OffboardSetpoint;

namespace {
const double kNan = std::numeric_limits<double>::quiet_NaN();
}

TEST(OffboardMap, MidcoursePositionVelocityAccelFeedforward) {
  OffboardSetpoint in;
  in.frame = 0;
  in.position_valid = true;
  in.velocity_valid = true;
  in.acceleration_valid = true;
  in.position = {10.0, 1.0, -5.0};
  in.velocity = {8.0, 0.2, 0.0};
  in.acceleration = {1.0, 0.0, 0.5};
  in.yaw = 0.3;
  in.yawspeed = 0.0;
  const auto m = map_offboard_setpoint(in, 42);
  ASSERT_TRUE(m.ok);
  EXPECT_TRUE(m.mode.position);
  EXPECT_FALSE(m.mode.velocity);
  EXPECT_FALSE(m.mode.acceleration);
  EXPECT_FALSE(m.mode.attitude);
  EXPECT_NEAR(m.sp.position[0], 10.f, 1e-5);
  EXPECT_NEAR(m.sp.velocity[0], 8.f, 1e-5);
  EXPECT_NEAR(m.sp.acceleration[0], 1.f, 1e-5);
  EXPECT_TRUE(std::isnan(m.sp.jerk[0]));
  EXPECT_EQ(m.sp.timestamp, 42u);
}

TEST(OffboardMap, TerminalAccelOnlyNansPositionVelocity) {
  OffboardSetpoint in;
  in.frame = 0;
  in.position_valid = false;
  in.velocity_valid = false;
  in.acceleration_valid = true;
  in.position = {kNan, kNan, kNan};
  in.velocity = {kNan, kNan, kNan};
  in.acceleration = {2.0, -1.0, 0.4};
  in.yaw = 1.2;
  const auto m = map_offboard_setpoint(in, 7);
  ASSERT_TRUE(m.ok);
  EXPECT_FALSE(m.mode.position);
  EXPECT_FALSE(m.mode.velocity);
  EXPECT_TRUE(m.mode.acceleration);
  EXPECT_TRUE(std::isnan(m.sp.position[0]));
  EXPECT_TRUE(std::isnan(m.sp.position[1]));
  EXPECT_TRUE(std::isnan(m.sp.position[2]));
  EXPECT_TRUE(std::isnan(m.sp.velocity[0]));
  EXPECT_NEAR(m.sp.acceleration[0], 2.f, 1e-5);
  EXPECT_NEAR(m.sp.acceleration[1], -1.f, 1e-5);
  EXPECT_NEAR(m.sp.yaw, 1.2f, 1e-5);
}

TEST(OffboardMap, EnuConvertsToNed) {
  OffboardSetpoint in;
  in.frame = 2;  // ENU: x=east, y=north, z=up
  in.position_valid = true;
  in.velocity_valid = true;
  in.acceleration_valid = true;
  in.position = {1.0, 2.0, 3.0};  // e, n, u
  in.velocity = {0.1, 0.2, 0.3};
  in.acceleration = {0.0, 0.0, 0.0};
  in.yaw = 0.0;  // ENU yaw 0 = east → NED yaw +π/2
  const auto m = map_offboard_setpoint(in, 1);
  ASSERT_TRUE(m.ok);
  EXPECT_NEAR(m.sp.position[0], 2.f, 1e-5);   // north
  EXPECT_NEAR(m.sp.position[1], 1.f, 1e-5);   // east
  EXPECT_NEAR(m.sp.position[2], -3.f, 1e-5);  // down
  EXPECT_NEAR(m.sp.velocity[0], 0.2f, 1e-5);
  EXPECT_NEAR(m.sp.velocity[2], -0.3f, 1e-5);
  EXPECT_NEAR(m.sp.yaw, static_cast<float>(1.5707963267948966), 1e-5);
}

TEST(OffboardMap, EcefRejected) {
  OffboardSetpoint in;
  in.frame = 1;
  in.position_valid = true;
  in.position = {1.0, 2.0, 3.0};
  const auto m = map_offboard_setpoint(in, 1);
  EXPECT_FALSE(m.ok);
}

TEST(OffboardMap, FinitePositionWhileClaimingAccelOnlyStillEnablesPositionLoop) {
  // Unused fields must be NaN. If GNC leaves a finite position while clearing
  // position_valid, the mapper still NaNs it so PX4 does not keep the P loop.
  OffboardSetpoint in;
  in.frame = 0;
  in.position_valid = false;
  in.velocity_valid = false;
  in.acceleration_valid = true;
  in.position = {9.0, 9.0, 9.0};
  in.acceleration = {0.5, 0.0, 0.0};
  const auto m = map_offboard_setpoint(in, 1);
  ASSERT_TRUE(m.ok);
  EXPECT_TRUE(m.mode.acceleration);
  EXPECT_FALSE(m.mode.position);
  EXPECT_TRUE(std::isnan(m.sp.position[0]));
}
