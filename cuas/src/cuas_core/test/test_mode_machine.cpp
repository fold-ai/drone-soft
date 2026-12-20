#include "cuas_core/mode_machine.hpp"

#include <gtest/gtest.h>

#include <string>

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

TEST(ModeMachine, AbortOnKinematicInfeasible) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.intercept_feasible = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
  EXPECT_NE(o.reason.find("infeasible"), std::string::npos);
}

TEST(ModeMachine, TerminalDoesNotAbortOnKinematicInfeasible) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 25.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.seeker_lock = true;
  in.seeker_range_m = 80.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  in.intercept_feasible = false;
  in.seeker_range_m = 8.0;
  in.range_m = 8.0;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
  EXPECT_FALSE(o.rtb);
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

TEST(ModeMachine, FovExitThenYawBackReacquire) {
  ModeConfig cfg;
  cfg.t_coast_seeker_fallback_s = 0.2;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_range_m = 40.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  in.seeker_lock = false;
  in.t_s = 1.0;
  EXPECT_EQ(mm.step(in).mode, Mode::CoastSeeker);
  in.t_s = 1.3;
  EXPECT_EQ(mm.step(in).mode, Mode::Reacquire);
  in.t_s = 4.0;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Reacquire);
  in.seeker_lock = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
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

TEST(ModeMachine, LostLockGoesCoastSeekerThenReacquire) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  cfg.t_coast_seeker_fallback_s = 0.80;
  cfg.t_acq_window_s = 2.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_range_m = 20.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  in.class_uas = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);

  in.seeker_lock = false;
  in.t_s = 1.0;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::CoastSeeker);
  EXPECT_FALSE(o.fire_ok);

  in.t_s = 1.0 + 0.81;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Reacquire);
  EXPECT_FALSE(o.fire_ok);

  in.seeker_lock = true;
  in.t_s = 2.0;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
}

TEST(ModeMachine, NoSeekerAcquireUntilCanisterAirborne) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  in.canister_required = true;
  in.canister_airborne = false;
  in.seeker_lock = true;
  in.seeker_range_m = 20.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Designated);
  EXPECT_FALSE(o.fire_ok);
  EXPECT_FALSE(o.allow_offboard);
  in.canister_airborne = true;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Terminal);
}

TEST(ModeMachine, WaitsForCanisterThenMidcourse) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  in.canister_required = true;
  in.canister_airborne = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Designated);
  EXPECT_TRUE(o.reason.find("canister") != std::string::npos);
  EXPECT_FALSE(o.allow_offboard);
  in.canister_airborne = true;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  EXPECT_TRUE(o.allow_offboard);
}

TEST(ModeMachine, SeekerLostInEngageGoesCoastSeeker) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  cfg.r_engage_m = 25.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_range_m = 20.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  in.predicted_miss_inside_envelope = true;
  in.range_m = 20.0;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  EXPECT_EQ(mm.step(in).mode, Mode::EngageWindow);
  in.seeker_lock = false;
  in.t_s = 1.0;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::CoastSeeker);
  EXPECT_FALSE(o.fire_ok);
  EXPECT_FALSE(o.arm_effector);
}

TEST(ModeMachine, TerminalHoldsLockInsideMinRangeThenFire) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 25.0;
  cfg.r_seeker_m = 400.0;
  cfg.r_engage_m = 25.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.seeker_lock = true;
  in.seeker_range_m = 80.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  in.seeker_range_m = 8.0;
  in.range_m = 8.0;
  in.predicted_miss_inside_envelope = true;
  in.capture_ok = false;  // pn_capture_ok is false below r_seeker_min
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::EngageWindow);
  EXPECT_TRUE(o.fire_ok);
  EXPECT_TRUE(o.arm_effector);
}

TEST(ModeMachine, MidcourseDoesNotFireOnUplinkEnvelopeAlone) {
  ModeMachine mm;
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.predicted_miss_inside_envelope = true;
  in.range_m = 10.0;
  in.seeker_lock = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  EXPECT_FALSE(o.fire_ok);
}

TEST(ModeMachine, FusionQualityFailClosedBlocksFireAndTerminal) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.seeker_lock = true;
  in.seeker_range_m = 20.0;
  in.seeker_quality = 0.9;
  in.capture_ok = true;
  in.fusion_ok = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  EXPECT_FALSE(o.fire_ok);

  in.fusion_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  in.predicted_miss_inside_envelope = true;
  in.range_m = 20.0;
  EXPECT_EQ(mm.step(in).mode, Mode::EngageWindow);
  in.fusion_ok = false;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::CoastSeeker);
  EXPECT_FALSE(o.fire_ok);
}

TEST(ModeMachine, BirdClassBlocksTerminal) {
  ModeConfig cfg;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  auto in = base(0);
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.seeker_lock = true;
  in.seeker_range_m = 20.0;
  in.seeker_quality = 0.95;
  in.capture_ok = true;
  in.class_bird = true;
  in.class_uas = false;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  EXPECT_FALSE(o.fire_ok);
}
