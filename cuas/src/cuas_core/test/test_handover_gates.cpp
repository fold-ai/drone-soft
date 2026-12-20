#include "cuas_core/handover_gates.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/vision_assoc.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(HandoverGates, DefaultsMatchV1Yaml) {
  HandoverGates g;
  EXPECT_DOUBLE_EQ(g.nis_azel_lock, 9.21);
  EXPECT_EQ(g.track_confirm_m, 3);
  EXPECT_EQ(g.track_confirm_n, 5);
  EXPECT_EQ(g.seeker_confirm_m, 3);
  EXPECT_EQ(g.seeker_confirm_n, 5);
  EXPECT_DOUBLE_EQ(g.q_lock_min, 0.55);
  EXPECT_DOUBLE_EQ(g.r_seeker_lock_m, 400.0);
  EXPECT_DOUBLE_EQ(g.r_seeker_min_m, 25.0);
  EXPECT_TRUE(g.no_fire_if_coasting);
  EXPECT_DOUBLE_EQ(g.target_size_m_min, 1.0);
  EXPECT_DOUBLE_EQ(g.target_size_m_max, 3.0);
  EXPECT_DOUBLE_EQ(g.target_size_m_default, 2.0);
}

TEST(MnConfirm, ThreeOfFive) {
  MnConfirm c(3, 5);
  c.push(true);
  c.push(false);
  c.push(true);
  EXPECT_FALSE(c.confirmed());
  c.push(true);
  EXPECT_TRUE(c.confirmed());
  EXPECT_EQ(c.hits(), 3);
}

TEST(QLock, MixesTerms) {
  HandoverGates g;
  const double q = q_lock(1.0, 0.0, false, 1.0, true, g);
  EXPECT_GT(q, 0.9);
  EXPECT_LT(q_lock(0.2, 20.0, true, 4.0, false, g), 0.4);
}

TEST(PnCapture, TenKmIsNotCapture) {
  HandoverGates g;
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.state.v = {40, 0, 0};
  FusionOutput f;
  f.valid = true;
  f.state.p = {10000, 0, -80};
  f.state.v = {-40, 0, 0};
  std::string why;
  EXPECT_FALSE(pn_capture_ok(own, f, g, &why));
  EXPECT_NE(why.find("beyond"), std::string::npos);

  f.state.p = {120, 0, -20};
  EXPECT_TRUE(pn_capture_ok(own, f, g, &why));
}

TEST(ModeMachine, DualConditionNeedsCapture) {
  ModeMachine mm;
  ModeInput in;
  in.t_s = 0;
  in.has_valid_designation = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.seeker_lock = true;
  in.seeker_quality = 0.9;
  in.seeker_range_m = 80.0;
  in.capture_ok = false;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
}

TEST(ModeMachine, LostLockGoesCoastSeekerThenReacquire) {
  ModeConfig cfg;
  cfg.t_coast_seeker_fallback_s = 0.3;
  cfg.t_acq_window_s = 0.4;
  cfg.r_seeker_min_m = 1.0;
  ModeMachine mm(cfg);
  ModeInput in;
  in.t_s = 0;
  in.has_valid_designation = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_quality = 0.9;
  in.seeker_range_m = 80.0;
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
  in.seeker_lock = false;
  in.t_s = 1.0;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::CoastSeeker);
  EXPECT_FALSE(o.fire_ok);
  EXPECT_FALSE(o.arm_effector);
  in.t_s = 1.5;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Reacquire);
  EXPECT_FALSE(o.fire_ok);
  in.t_s = 5.0;
  in.uplink_fresh = true;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Reacquire);  // cue valid → keep yawing, not abort
  in.uplink_fresh = false;
  in.t_s = 5.5;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
}

TEST(ModeMachine, PersonClassAbortsFailClosed) {
  ModeMachine mm;
  ModeInput in;
  in.t_s = 0;
  in.has_valid_designation = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.class_person = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
}

TEST(ModeMachine, BirdBlocksFire) {
  ModeMachine mm;
  ModeInput in;
  in.t_s = 0;
  in.has_valid_designation = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  mm.step(in);
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  mm.step(in);
  in.seeker_lock = true;
  in.seeker_quality = 0.9;
  in.seeker_range_m = 40.0;
  in.capture_ok = true;
  mm.step(in);
  in.predicted_miss_inside_envelope = true;
  in.range_m = 10.0;
  in.class_bird = true;
  auto o = mm.step(in);
  EXPECT_NE(o.mode, Mode::EngageWindow);
  EXPECT_FALSE(o.fire_ok);
}
