#include "cuas_core/kalibr_camchain.hpp"
#include "cuas_core/vision_assoc.hpp"

#include <cmath>
#include <fstream>
#include <gtest/gtest.h>
#include <string>

using namespace cuas;

namespace {

#ifndef CUAS_CAMCHAIN_SIL_YAML
#define CUAS_CAMCHAIN_SIL_YAML ""
#endif

const char* sil_yaml() {
  static const char* p = CUAS_CAMCHAIN_SIL_YAML;
  return p;
}

Ownship north() {
  Ownship o;
  o.valid = true;
  o.yaw_rad = 0.0;
  o.qw = 1.0;
  return o;
}

CameraModel sil_cam() { return camera_from_camchain(sil_placeholder_camchain()); }

}  // namespace

TEST(KalibrCamchain, SilFrameMapsImuXToOpticalZ) {
  const auto c = sil_placeholder_camchain();
  const Vec3 forward = c.R_cam_imu() * Vec3::UnitX();
  const Vec3 right = c.R_cam_imu() * Vec3::UnitY();
  const Vec3 down = c.R_cam_imu() * Vec3::UnitZ();
  EXPECT_NEAR(forward.z(), 1.0, 1e-9);
  EXPECT_NEAR(right.x(), 1.0, 1e-9);
  EXPECT_NEAR(down.y(), 1.0, 1e-9);
  EXPECT_NEAR(c.T_cam_imu.determinant(), 1.0, 1e-9);
  EXPECT_FALSE(c.measured);
  EXPECT_NEAR(c.timeshift_cam_imu, 0.0, 1e-12);
}

TEST(KalibrCamchain, LoadSilYamlMatchesPlaceholder) {
  const char* path = sil_yaml();
  ASSERT_TRUE(path != nullptr && path[0] != '\0') << "CUAS_CAMCHAIN_SIL_YAML not set";
  KalibrCamchain loaded;
  std::string err;
  ASSERT_TRUE(load_kalibr_camchain(path, &loaded, &err)) << err;
  const auto sil = sil_placeholder_camchain();
  EXPECT_TRUE(loaded.loaded_from_file);
  EXPECT_FALSE(loaded.measured);
  EXPECT_EQ(loaded.source, "sil_placeholder");
  EXPECT_NE(loaded.reason.find("cannot run kalibr"), std::string::npos);
  EXPECT_NEAR(loaded.timeshift_cam_imu, 0.0, 1e-12);
  EXPECT_NEAR((loaded.T_cam_imu - sil.T_cam_imu).norm(), 0.0, 1e-9);
  EXPECT_NEAR(loaded.intrinsics[0], sil.intrinsics[0], 1e-3);
  EXPECT_EQ(loaded.width, 640);
  EXPECT_EQ(loaded.height, 480);
  EXPECT_NEAR(loaded.sigma_extrinsics_rad, sil.sigma_extrinsics_rad, 1e-8);
  EXPECT_NEAR(loaded.k_sigma, 3.0, 1e-9);
}

TEST(KalibrCamchain, MissingTCamImuFails) {
  const char* path = "/tmp/cuas_camchain_missing_T.yaml";
  std::ofstream(path) << "cam0:\n  timeshift_cam_imu: 0.0\n  intrinsics: [100, 100, 50, 50]\n";
  KalibrCamchain c;
  std::string err;
  EXPECT_FALSE(load_kalibr_camchain(path, &c, &err));
  EXPECT_NE(err.find("T_cam_imu"), std::string::npos);
}

TEST(KalibrProjection, SilPutsBodyForwardOnPrincipalPoint) {
  const auto chain = sil_placeholder_camchain();
  const auto cam = sil_cam();
  double u = 0, v = 0;
  ASSERT_TRUE(project_ned_to_image(north(), Vec3(80.0, 0.0, 0.0), chain, cam, u, v));
  EXPECT_NEAR(u, cam.cx, 2.0);
  EXPECT_NEAR(v, cam.cy, 2.0);
}

TEST(KalibrProjection, IdentityTMissesForwardTarget) {
  const auto chain = identity_camchain();
  const auto cam = sil_cam();
  double u = 0, v = 0;
  // Optical = FRD: p_cam.z is down, not out the lens → behind / off FOV.
  EXPECT_FALSE(project_ned_to_image(north(), Vec3(80.0, 0.0, 0.0), chain, cam, u, v));
}

TEST(CueGate, RssIsHypotOfRadarYawExtrinsics) {
  const auto chain = sil_placeholder_camchain();
  const auto cam = sil_cam();
  const CueGate g = rss_cue_gate(cam, chain);
  const double expect = std::sqrt(chain.sigma_radar_rad * chain.sigma_radar_rad +
                                  chain.sigma_yaw_rad * chain.sigma_yaw_rad +
                                  chain.sigma_extrinsics_rad * chain.sigma_extrinsics_rad);
  EXPECT_NEAR(g.sigma_rss_rad, expect, 1e-12);
  EXPECT_NEAR(g.k_sigma, 3.0, 1e-12);
  EXPECT_NEAR(g.gate_rad, 3.0 * expect, 1e-12);
  EXPECT_GT(g.gate_px, 1.0);
}

TEST(CueGate, HalfSigmaInsideFourSigmaOutside) {
  const auto chain = sil_placeholder_camchain();
  const auto cam = sil_cam();
  const CueGate g = rss_cue_gate(cam, chain);
  const double u0 = cam.cx;
  const double v0 = cam.cy;
  EXPECT_TRUE(in_rss_cue_gate(u0 + 0.5 * g.sigma_px, v0, u0, v0, g));
  EXPECT_FALSE(in_rss_cue_gate(u0 + 4.0 * g.sigma_px, v0, u0, v0, g));
}

TEST(CueGate, LargerExtrinsicsGrowsGate) {
  auto tight = sil_placeholder_camchain();
  auto sloppy = sil_placeholder_camchain();
  tight.sigma_extrinsics_rad = 0.1 * 0.017453292519943295;
  sloppy.sigma_extrinsics_rad = 1.0 * 0.017453292519943295;
  const auto cam = sil_cam();
  const CueGate a = rss_cue_gate(cam, tight);
  const CueGate b = rss_cue_gate(cam, sloppy);
  EXPECT_GT(b.gate_px, a.gate_px);
  EXPECT_GT(b.gate_rad, a.gate_rad);
}

TEST(VisionAssoc, UsesSilTCamImuNotIdentity) {
  const auto cam = sil_cam();
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.yaw_rad = 0.0;
  cue.range_m = 80.0;

  ImageDetection on_axis;
  ASSERT_TRUE(project_cue_to_image(cue, sil_placeholder_camchain(), cam, on_axis.u, on_axis.v));
  on_axis.w = 12;
  on_axis.h = 10;
  on_axis.score = 0.9;
  on_axis.class_id = 1;

  HandoverConfig cfg;
  cfg.camchain = sil_placeholder_camchain();
  cfg.sigma_px = 8.0;
  cfg.nis_gate = 9.21;
  cfg.los_gate_rad = 0.04;
  ASSERT_TRUE(associate_to_uplink({on_axis}, cue, cam, cfg).ok);

  cfg.camchain = identity_camchain();
  EXPECT_FALSE(associate_to_uplink({on_axis}, cue, cam, cfg).ok);
}

TEST(VisionAssoc, RssCueRejectsFarClutter) {
  const auto cam = sil_cam();
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.yaw_rad = 0.0;
  cue.range_m = 80.0;

  ImageDetection clutter;
  const auto chain = sil_placeholder_camchain();
  double u = 0, v = 0;
  ASSERT_TRUE(project_ned_to_image(north(), Vec3(80.0, 25.0, 0.0), chain, cam, u, v));
  clutter.u = u;
  clutter.v = v;
  clutter.w = 12;
  clutter.h = 10;
  clutter.score = 0.95;
  clutter.class_id = 1;

  HandoverConfig cfg;
  cfg.camchain = chain;
  cfg.los_gate_rad = 1.0;  // SIL-wide angle gate; RSS must still reject
  cfg.sigma_px = 8.0;
  cfg.nis_gate = 9.21;
  EXPECT_FALSE(associate_to_uplink({clutter}, cue, cam, cfg).ok);
}

TEST(VisionAssoc, DetectionAtHalfSigmaAssociates) {
  const auto cam = sil_cam();
  const auto chain = sil_placeholder_camchain();
  PredLos cue;
  cue.valid = true;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.range_m = 80.0;
  ImageDetection d;
  ASSERT_TRUE(project_cue_to_image(cue, chain, cam, d.u, d.v));
  const CueGate g = rss_cue_gate(cam, chain);
  d.u += 0.5 * g.sigma_px;
  d.w = 12;
  d.h = 10;
  d.score = 0.9;
  d.class_id = 1;
  HandoverConfig cfg;
  cfg.camchain = chain;
  cfg.sigma_px = 8.0;
  cfg.los_gate_rad = 0.05;
  EXPECT_TRUE(associate_to_uplink({d}, cue, cam, cfg).ok);
}
