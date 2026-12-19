#include "cuas_core/camera_model.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/reacquire.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(Guidance, PnClosesOnHeadOnTarget) {
  Ownship own;
  own.valid = true;
  own.state.p = {0.0, 0.0, -20.0};
  own.state.v = {10.0, 0.0, 0.0};

  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {80.0, 0.0, -20.0};
  tgt.state.v = {-10.0, 0.0, 0.0};

  GuidanceConfig cfg;
  const auto cmd = compute_guidance(own, tgt, cfg, Mode::Midcourse, nullptr);
  ASSERT_TRUE(cmd.valid);
  EXPECT_GT(cmd.vel_ned.x(), 0.0);
  EXPECT_LT(cmd.t_go_s, 20.0);
  EXPECT_LT(cmd.predicted_miss_m, 5.0);
}

TEST(Guidance, ApnUsesTargetAccel) {
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.state.v = {15, 0, 0};
  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {100, 20, -20};
  tgt.state.v = {-8, 0, 0};
  tgt.state.a = {0, 4, 0};
  tgt.state.accel_valid = true;
  GuidanceConfig cfg;
  cfg.use_apn = true;
  const auto apn = compute_guidance(own, tgt, cfg, Mode::Midcourse, nullptr);
  cfg.use_apn = false;
  const auto pn = compute_guidance(own, tgt, cfg, Mode::Midcourse, nullptr);
  ASSERT_TRUE(apn.valid && pn.valid);
  EXPECT_GT((apn.accel_ned - pn.accel_ned).norm(), 0.1);
}

TEST(Guidance, TerminalAccelOnlyUsesFusedRange) {
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.state.v = {20, 0, 0};
  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {80, 0, -20};
  tgt.state.v = {-10, 0, 0};
  tgt.range_m = 80.0;
  SeekerMeasurement s;
  s.locked = true;
  s.associated = true;
  s.az_rad = 0.0;
  s.el_rad = 0.0;
  s.range_m = 3.0;  // must be ignored
  s.los_rate_az = 0.01;
  GuidanceConfig cfg;
  const auto cmd = compute_guidance(own, tgt, cfg, Mode::Terminal, &s);
  ASSERT_TRUE(cmd.valid);
  EXPECT_FALSE(cmd.position_valid);
  EXPECT_FALSE(cmd.velocity_valid);
  EXPECT_TRUE(cmd.acceleration_valid);
}

TEST(Kinematics, PredictUsesTvalidNotNow) {
  KinematicState s;
  s.p = {0, 0, 0};
  s.v = {10, 0, 0};
  const auto p = cv_predict(s, 0.2);
  EXPECT_NEAR(p.p.x(), 2.0, 1e-9);
}

TEST(Reacquire, YawTowardPredictedLosAfterFovExit) {
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.yaw_rad = 0.8;  // nose well right of the target at +x
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.yaw_rad = own.yaw_rad;
  cue.range_m = 80.0;
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  const auto turn = compute_reacquire_turn(own, cue, nullptr, cam);
  ASSERT_TRUE(turn.valid);
  EXPECT_TRUE(turn.off_fov);
  EXPECT_LT(turn.az_body_rad, -0.3);  // target left of nose → yaw left
  EXPECT_LT(turn.yaw_rate_rps, 0.0);
  EXPECT_NEAR(turn.yaw_cmd_rad, 0.0, 1e-9);

  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {80, 0, -20};
  tgt.range_m = 80.0;
  const auto cmd = compute_guidance(own, tgt, {}, Mode::Reacquire, nullptr);
  ASSERT_TRUE(cmd.valid);
  EXPECT_LT(cmd.yaw_rate_rps, 0.0);
  EXPECT_NEAR(wrap_pi(cmd.yaw_rad), 0.0, 0.05);

  // Strapdown 90–120°: 0.8 rad heading error is still in FOV; walk further off-frame.
  Ownship yawed = own;
  yawed.yaw_rad = 1.20;
  const auto off = compute_guidance(yawed, tgt, {}, Mode::Reacquire, nullptr);
  ASSERT_TRUE(off.valid);
  EXPECT_FALSE(off.position_valid);
  EXPECT_FALSE(off.velocity_valid);
  EXPECT_TRUE(off.acceleration_valid);
  EXPECT_LT(off.yaw_rate_rps, 0.0);
}
