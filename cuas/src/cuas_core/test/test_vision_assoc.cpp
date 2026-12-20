#include "cuas_core/camera_model.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/vision_assoc.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(CameraModel, RoundTripPixel) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  double u = 0, v = 0;
  ASSERT_TRUE(cam.project(0.02, -0.01, u, v));
  double az = 0, el = 0;
  cam.unproject(u, v, az, el);
  EXPECT_NEAR(az, 0.02, 0.005);
  EXPECT_NEAR(el, -0.01, 0.005);
}

TEST(VisionAssoc, GatesByPredictedLos) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PredLos cue;
  cue.valid = true;
  cue.track_id = 42;
  cue.az_rad = 0.1;
  cue.el_rad = 0.0;
  cue.yaw_rad = 0.0;
  cue.range_m = 80.0;

  ImageDetection on_los;
  cam.project(0.1, 0.0, on_los.u, on_los.v);
  on_los.w = 12;
  on_los.h = 10;
  on_los.score = 0.9;
  on_los.class_id = 1;

  ImageDetection clutter;
  cam.project(-0.12, 0.05, clutter.u, clutter.v);
  clutter.w = 20;
  clutter.h = 18;
  clutter.score = 0.95;
  clutter.class_id = 1;

  HandoverConfig cfg;
  cfg.los_gate_rad = 0.04;
  cfg.nis_gate = 9.21;
  cfg.sigma_px = 8.0;
  const auto hit = associate_to_uplink({clutter, on_los}, cue, cam, cfg);
  ASSERT_TRUE(hit.ok);
  EXPECT_NEAR(hit.det.u, on_los.u, 1.0);
  EXPECT_LT(hit.nis, 9.21);

  PredLos other;
  other.valid = true;
  other.az_rad = -0.2;
  other.el_rad = 0.1;
  EXPECT_FALSE(associate_to_uplink({on_los}, other, cam, cfg).ok);
}

TEST(VisionAssoc, AmbiguityRejectsTwoInGate) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.yaw_rad = 0.0;
  ImageDetection a, b;
  cam.project(0.002, 0.0, a.u, a.v);
  cam.project(-0.002, 0.0, b.u, b.v);
  a.score = b.score = 0.9;
  a.class_id = b.class_id = 1;
  HandoverConfig cfg;
  cfg.sigma_px = 12.0;
  cfg.nis_gate = 9.21;
  cfg.los_gate_rad = 0.05;
  const auto r = associate_to_uplink({a, b}, cue, cam, cfg);
  EXPECT_TRUE(r.ambiguous);
  EXPECT_FALSE(r.ok);
}

TEST(VisionAssoc, BirdNeverAssociates) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  ImageDetection b;
  cam.project(0.0, 0.0, b.u, b.v);
  b.score = 0.99;
  b.w = 20;
  b.h = 16;
  b.class_id = static_cast<uint8_t>(Classification::Bird);
  HandoverConfig cfg;
  EXPECT_FALSE(associate_to_uplink({b}, cue, cam, cfg).ok);
}

TEST(VisionAssoc, PersonNeverAssociates) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  ImageDetection p;
  cam.project(0.0, 0.0, p.u, p.v);
  p.score = 0.99;
  p.class_id = static_cast<uint8_t>(Classification::Person);
  HandoverConfig cfg;
  EXPECT_FALSE(associate_to_uplink({p}, cue, cam, cfg).ok);
}

TEST(HandoverGate, TenKmStaysMidcourse) {
  HandoverConfig cfg;
  cfg.r_seeker_m = 400.0;
  std::string why;
  EXPECT_FALSE(vision_terminal_ok(true, 0.9, 10000.0, cfg, &why));
  EXPECT_NE(why.find("mid-course"), std::string::npos);
  EXPECT_TRUE(vision_terminal_ok(true, 0.9, 80.0, cfg, &why));
}

TEST(HandoverGate, ModeMachineRespectsRange) {
  ModeConfig mc;
  mc.r_seeker_m = 400.0;
  mc.r_seeker_min_m = 25.0;
  ModeMachine mm(mc);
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
  in.seeker_range_m = 10000.0;
  in.capture_ok = true;
  EXPECT_EQ(mm.step(in).mode, Mode::Midcourse);

  in.seeker_range_m = 90.0;
  EXPECT_EQ(mm.step(in).mode, Mode::Terminal);
}
