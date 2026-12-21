#include "cuas_core/camera_model.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/reacquire.hpp"

#include <gtest/gtest.h>

#include <string>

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

TEST(Kinematics, LeadInterceptIsCollisionTriangleNotCurrentPos) {
  const Vec3 own{0.0, 0.0, 0.0};
  const Vec3 tgt{1600.0, 0.0, -80.0};
  const Vec3 vt{-kmh_to_mps(200.0), 0.0, 0.0};  // 200 km/h inbound
  const auto lead = solve_lead_intercept(own, tgt, vt);
  ASSERT_TRUE(lead.feasible) << lead.reason;
  EXPECT_LT(lead.intercept_ned.x(), tgt.x());  // lead, not current
  EXPECT_GT(lead.intercept_ned.x(), 0.0);
  EXPECT_GT(lead.t_go_s, 1.0);
  EXPECT_LT(lead.t_go_s, 30.0);
  EXPECT_NEAR(lead.interceptor_speed_mps, kInterceptorCruiseMps, 1.0);
  EXPECT_NEAR(lead.target_speed_mps, kmh_to_mps(200.0), 0.1);
  // Interceptor arrives at p_int at t_go at cruise speed.
  EXPECT_NEAR((lead.intercept_ned - own).norm(), lead.interceptor_speed_mps * lead.t_go_s, 2.0);
}

TEST(Kinematics, TooFastTargetFailClosed) {
  const Vec3 own{0, 0, 0};
  const Vec3 tgt{400.0, 0, -40};
  const Vec3 vt{-kmh_to_mps(900.0), 0, 0};  // above 800 km/h envelope
  const auto lead = solve_lead_intercept(own, tgt, vt);
  EXPECT_FALSE(lead.feasible);
  EXPECT_STREQ(lead.reason, "too fast");
}

TEST(Kinematics, RecedingFasterThanInterceptorFailClosed) {
  InterceptBounds b;
  b.interceptor_v_min_mps = kmh_to_mps(400.0);
  b.interceptor_v_max_mps = kmh_to_mps(600.0);
  const Vec3 own{0, 0, 0};
  const Vec3 tgt{300.0, 0, -40};
  const Vec3 vt{kmh_to_mps(700.0), 0, 0};  // fleeing at 700, interceptor max 600
  const auto lead = solve_lead_intercept(own, tgt, vt, b);
  EXPECT_FALSE(lead.feasible);
  EXPECT_TRUE(std::string(lead.reason) == "wrong heading" || std::string(lead.reason) == "too far")
      << lead.reason;
}

TEST(Kinematics, InterceptOutsideFenceFailClosed) {
  InterceptBounds b;
  b.fence_radius_m = 200.0;
  const Vec3 own{0, 0, 0};
  const Vec3 tgt{1800.0, 0, -40};
  const Vec3 vt{kmh_to_mps(150.0), 0, 0};  // outbound, intercept still far
  const auto lead = solve_lead_intercept(own, tgt, vt, b);
  EXPECT_FALSE(lead.feasible);
  EXPECT_STREQ(lead.reason, "outside geofence");
}

TEST(Guidance, TerminalKeepsSeekerLosWhenLeadInfeasible) {
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.state.v = {kInterceptorCruiseMps, 0, 0};
  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {12.0, 4.0, -20.0};
  tgt.state.v = {kmh_to_mps(900.0), 0, 0};  // above envelope — midcourse would fail-close
  tgt.state.a = {0.0, 6.0, 0.0};
  tgt.state.accel_valid = true;
  tgt.range_m = 12.0;
  SeekerMeasurement s;
  s.locked = true;
  s.associated = true;
  s.az_rad = 0.32;
  s.el_rad = 0.0;
  s.los_rate_az = 0.05;
  GuidanceConfig cfg;
  const auto mid = compute_guidance(own, tgt, cfg, Mode::Midcourse, nullptr);
  EXPECT_FALSE(mid.valid);
  EXPECT_FALSE(mid.kinematic_feasible);
  const auto term = compute_guidance(own, tgt, cfg, Mode::Terminal, &s);
  ASSERT_TRUE(term.valid);
  EXPECT_FALSE(term.kinematic_feasible);
  EXPECT_TRUE(term.acceleration_valid);
  EXPECT_GT(term.accel_ned.norm(), 0.0);
}

TEST(Kinematics, CrossingGeometryUsesEnvelopeSpeedNotJustCruise) {
  // Target crosses north of the pad. Cruise-only PIP can miss; the 400–600 km/h
  // sample must still find a collision-triangle intercept inside the fence.
  InterceptBounds b;
  b.fence_radius_m = 2000.0;
  const Vec3 own{0.0, 0.0, -40.0};
  const Vec3 tgt{900.0, 420.0, -40.0};
  const Vec3 vt{-kmh_to_mps(350.0), kmh_to_mps(80.0), 0.0};
  const auto lead = solve_lead_intercept(own, tgt, vt, b);
  ASSERT_TRUE(lead.feasible) << lead.reason;
  EXPECT_GE(lead.interceptor_speed_mps, kInterceptorVMinMps - 1.0);
  EXPECT_LE(lead.interceptor_speed_mps, kInterceptorVMaxMps + 1.0);
  EXPECT_LT(std::hypot(lead.intercept_ned.x(), lead.intercept_ned.y()), 2000.0);
  EXPECT_NEAR((lead.intercept_ned - own).norm(), lead.interceptor_speed_mps * lead.t_go_s, 3.0);
}

TEST(Guidance, PnUsesLeadIntercept) {
  Ownship own;
  own.valid = true;
  own.state.p = {0.0, 0.0, -20.0};
  own.state.v = {kInterceptorCruiseMps, 0.0, 0.0};
  FusionOutput tgt;
  tgt.valid = true;
  tgt.state.p = {1600.0, 40.0, -80.0};
  tgt.state.v = {-kmh_to_mps(200.0), 0.0, 0.0};
  GuidanceConfig cfg;
  const auto cmd = compute_guidance(own, tgt, cfg, Mode::Midcourse, nullptr);
  ASSERT_TRUE(cmd.valid);
  ASSERT_TRUE(cmd.kinematic_feasible);
  EXPECT_LT(cmd.intercept_ned.x(), tgt.state.p.x());
  EXPECT_GT(cmd.vel_ned.norm(), kInterceptorVMinMps - 1.0);
  EXPECT_LE(cmd.vel_ned.norm(), kInterceptorVMaxMps + 1.0);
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
