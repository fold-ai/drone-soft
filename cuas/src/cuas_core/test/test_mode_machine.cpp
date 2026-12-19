#include "cuas_core/mode_machine.hpp"

#include <gtest/gtest.h>

using namespace cuas;

static ModeInput base(double t) {
  ModeInput in;
  in.t_s = t;
  in.has_valid_designation = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  return in;
}

TEST(ModeMachine, IdleUntilDesignated) {
  ModeMachine mm;
  ModeInput in;
  in.t_s = 0.0;
  EXPECT_EQ(mm.step(in).mode, Mode::Idle);
  in.has_valid_designation = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Designated);
}

TEST(ModeMachine, NoOffboardUntilArmed) {
  ModeMachine mm;
  auto in = base(0);
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Designated);
  EXPECT_FALSE(o.allow_offboard);
}

TEST(ModeMachine, MidcourseOnUplinkAfterArm) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  EXPECT_TRUE(o.allow_offboard);
}

TEST(ModeMachine, TerminalOnSeekerLockAndRange) {
  ModeConfig cfg;
  cfg.r_seeker_m = 50.0;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_range_m = 40.0;
  in.seeker_quality = 0.8;
  in.capture_ok = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
}

TEST(ModeMachine, CoastThenAbortOnDropout) {
  ModeConfig cfg;
  cfg.t_coast_s = 0.4;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.uplink_fresh = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::CoastUplink);
  in.t_s = 1.0;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
  EXPECT_TRUE(o.abort_effector);
}

TEST(ModeMachine, AbortOnGeofence) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.geofence_ok = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
}

TEST(ModeMachine, AbortOnOperator) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.operator_abort = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
}

TEST(ModeMachine, CoastToTerminalIfSeekerLocks) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.uplink_fresh = false;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_range_m = 30.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
}
