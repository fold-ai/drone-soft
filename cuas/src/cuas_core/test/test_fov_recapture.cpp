#include "cuas_core/fov_recapture.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>

using namespace cuas;

namespace {

Ownship facing_north() {
  Ownship o;
  o.valid = true;
  o.t_s = 1.0;
  o.state.p = {0.0, 0.0, -20.0};
  o.state.v = {12.0, 0.0, 0.0};
  o.yaw_rad = 0.0;
  o.qw = 1.0;
  return o;
}

SeekerMeasurement last_lock(double t, double az, double el, double waz = 0.0, double wel = 0.0) {
  SeekerMeasurement s;
  s.t_s = t;
  s.locked = true;
  s.associated = true;
  s.associated_track_id = 7;
  s.az_rad = az;
  s.el_rad = el;
  s.los_rate_az = waz;
  s.los_rate_el = wel;
  s.quality = 0.8;
  s.classification = Classification::Uas;
  return s;
}

TrackUpdate uplink_at(double t_valid, const Vec3& p, const Vec3& v) {
  TrackUpdate u;
  u.track_id = 7;
  u.seq = 1;
  u.t_valid_s = t_valid;
  u.state.p = p;
  u.state.v = v;
  u.covariance = Mat6::Identity();
  u.quality = TrackQuality::Confirmed;
  u.classification = Classification::Uas;
  return u;
}

RecaptureConfig strapdown() {
  RecaptureConfig c;
  c.cam = CameraModel::from_fov(640, 480, 1.745, 1.22);
  c.fov_az_rad = 1.745;
  c.fov_el_rad = 1.22;
  return c;
}

}  // namespace

TEST(FovRecapture, InFovNoCommand) {
  RecaptureInput in;
  in.t_now_s = 1.0;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.0, 0.05, 0.0);
  auto u = uplink_at(0.95, {40.0, 1.0, -20.0}, {-5.0, 0.0, 0.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_TRUE(r.in_fov);
  EXPECT_FALSE(r.needed);
}

TEST(FovRecapture, WalksOffRightYawPositive) {
  // 100° HFOV → half ≈ 50°. Target walks east past the right edge.
  RecaptureInput in;
  in.t_now_s = 1.30;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, 0.80, 0.0, 0.70, 0.0);  // leaving the right edge, still in FOV
  auto u = uplink_at(1.10, {30.0, 55.0, -20.0}, {0.0, 12.0, 0.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_FALSE(r.in_fov);
  EXPECT_TRUE(r.needed);
  EXPECT_GT(r.az_cam_rad, 0.5);
  EXPECT_GT(r.yaw_error_rad, 0.15);
  EXPECT_GT(r.accel_ned.y(), 0.5);
  EXPECT_GT(r.yaw_rad, in.own.yaw_rad);
}

TEST(FovRecapture, WalksOffLeftYawNegative) {
  RecaptureInput in;
  in.t_now_s = 1.30;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, -0.80, 0.0, -0.70, 0.0);
  auto u = uplink_at(1.10, {30.0, -55.0, -20.0}, {0.0, -12.0, 0.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_TRUE(r.needed);
  EXPECT_LT(r.az_cam_rad, -0.5);
  EXPECT_LT(r.yaw_error_rad, -0.15);
  EXPECT_LT(r.accel_ned.y(), -0.5);
}

TEST(FovRecapture, WalksOffTopPitchUp) {
  RecaptureInput in;
  in.t_now_s = 1.20;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, 0.0, 0.55, 0.0, 0.40);
  auto u = uplink_at(1.05, {40.0, 0.0, -55.0}, {0.0, 0.0, -8.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_TRUE(r.needed);
  EXPECT_GT(r.el_cam_rad, 0.3);
  EXPECT_GT(r.pitch_error_rad, 0.3);
  EXPECT_LT(r.accel_ned.z(), -0.5);  // NED down: climb to pitch the strapdown camera up
}

TEST(FovRecapture, WalksOffBottomPitchDown) {
  RecaptureInput in;
  in.t_now_s = 1.20;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, 0.0, -0.55, 0.0, -0.40);
  auto u = uplink_at(1.05, {40.0, 0.0, 8.0}, {0.0, 0.0, 8.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_TRUE(r.needed);
  EXPECT_LT(r.el_cam_rad, -0.3);
  EXPECT_LT(r.pitch_error_rad, -0.3);
  EXPECT_GT(r.accel_ned.z(), 0.5);
}

TEST(FovRecapture, SeekerCoastWithoutUplink) {
  RecaptureInput in;
  in.t_now_s = 1.25;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, 0.70, 0.0, 1.20, 0.0);  // 0.25 s coast → ~1.0 rad, off 50° half-FOV
  in.last_seeker = &s;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_EQ(r.source, RecaptureSource::SeekerCoast);
  EXPECT_TRUE(r.needed);
  EXPECT_GT(r.yaw_error_rad, 0.2);
}

TEST(FovRecapture, UplinkOnlyAfterSeekerStale) {
  RecaptureInput in;
  in.t_now_s = 3.00;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(0.50, 0.10, 0.0);  // 2.5 s old > t_seeker_max
  auto u = uplink_at(2.90, {25.0, 50.0, -20.0}, {0.0, 5.0, 0.0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_EQ(r.source, RecaptureSource::Uplink);
  EXPECT_TRUE(r.needed);
  EXPECT_GT(r.yaw_error_rad, 0.2);
}

TEST(FovRecapture, PredictUsesTvalidNotPacketTime) {
  RecaptureInput in;
  in.t_now_s = 1.40;
  in.own = facing_north();
  in.designated_track_id = 7;
  // At t_valid the target is still in FOV (east 8 m). Treating the packet as "now"
  // would keep it in-frame; predicting 0.4 s of east motion walks it off the 50° edge.
  auto u = uplink_at(1.00, {30.0, 8.0, -20.0}, {0.0, 80.0, 0.0});
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_EQ(r.source, RecaptureSource::Uplink);
  EXPECT_TRUE(r.needed) << "cv_predict from t_valid must place the target off the right edge";
  EXPECT_GT(r.az_cam_rad, 0.87);
}

TEST(FovRecapture, MismatchedTrackIdDropsSeeker) {
  RecaptureInput in;
  in.t_now_s = 1.0;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.0, 1.2, 0.0);
  s.associated_track_id = 99;
  auto u = uplink_at(0.95, {40.0, 1.0, -20.0}, {0, 0, 0});
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_EQ(r.source, RecaptureSource::Uplink);
  EXPECT_FALSE(r.needed);
}

TEST(FovRecapture, BlendPrefersFreshSeekerSide) {
  RecaptureInput in;
  in.t_now_s = 1.02;
  in.own = facing_north();
  in.designated_track_id = 7;
  auto s = last_lock(1.00, -1.10, 0.0, 0.0, 0.0);  // just left the LEFT edge
  auto u = uplink_at(0.90, {30.0, 80.0, -20.0}, {0.0, 0.0, 0.0});  // uplink says right
  in.last_seeker = &s;
  in.uplink = &u;
  const auto r = compute_fov_recapture(in, strapdown());
  ASSERT_TRUE(r.prediction_valid);
  EXPECT_EQ(r.source, RecaptureSource::Blended);
  EXPECT_LT(r.az_cam_rad, 0.0) << "fresh seeker (dt=20 ms) must dominate the blend";
  EXPECT_TRUE(r.needed);
}

TEST(FovRecapture, ApplyForcesAccelYawNanPv) {
  RecaptureCommand recap;
  recap.needed = true;
  recap.prediction_valid = true;
  recap.yaw_rad = 0.4;
  recap.accel_ned = {1.0, 4.0, 0.0};
  GuidanceCommand cmd;
  cmd.valid = true;
  cmd.position_valid = true;
  cmd.velocity_valid = true;
  cmd.yaw_rad = 0.0;
  cmd.accel_ned = {9.0, 0.0, 0.0};
  GuidanceConfig g;
  const auto out = apply_fov_recapture(cmd, recap, g);
  EXPECT_TRUE(out.valid);
  EXPECT_FALSE(out.position_valid);
  EXPECT_FALSE(out.velocity_valid);
  EXPECT_TRUE(out.acceleration_valid);
  EXPECT_NEAR(out.yaw_rad, 0.4, 1e-12);
  EXPECT_NEAR(out.accel_ned.y(), 4.0, 1e-12);
}

TEST(FovRecapture, LatchIgnoresUnlockedAndMismatch) {
  SeekerMeasurement latched;
  auto good = last_lock(1.0, 0.1, 0.0);
  EXPECT_TRUE(latch_last_seeker(good, 7, &latched));
  auto empty = last_lock(1.1, 0.0, 0.0);
  empty.locked = false;
  empty.associated = false;
  empty.associated_track_id = 0;
  EXPECT_FALSE(latch_last_seeker(empty, 7, &latched));
  EXPECT_NEAR(latched.az_rad, 0.1, 1e-12);
}

TEST(FovRecapture, ClosedLoopWalkOffFrameRecaptures) {
  RecaptureConfig cfg = strapdown();
  Ownship own = facing_north();
  own.state.v = Vec3::Zero();
  KinematicState tgt;
  tgt.p = {35.0, 60.0, -20.0};  // already off the right edge
  tgt.v = {0.0, 4.0, 0.0};

  SeekerMeasurement latched = last_lock(0.0, 0.80, 0.0, 0.5, 0.0);
  bool saw_need = false;
  bool back_in = false;
  double t = 0.20;
  const double dt = 0.02;
  for (int i = 0; i < 250; ++i) {
    TrackUpdate u = uplink_at(t - 0.05, cv_predict(tgt, -0.05).p, tgt.v);
    RecaptureInput in;
    in.t_now_s = t;
    in.own = own;
    in.designated_track_id = 7;
    in.last_seeker = &latched;
    in.uplink = &u;
    const auto recap = compute_fov_recapture(in, cfg);
    ASSERT_TRUE(recap.prediction_valid);
    if (recap.needed) {
      saw_need = true;
      own.yaw_rad += std::clamp(recap.yaw_error_rad, -0.08, 0.08);
      own.state.v += recap.accel_ned * dt;
      own.state.p += own.state.v * dt;
    } else {
      back_in = recap.in_fov;
      break;
    }
    tgt = cv_predict(tgt, dt);
    t += dt;
  }
  EXPECT_TRUE(saw_need);
  EXPECT_TRUE(back_in) << "yaw/accel recapture should put the walking target back in the 100° FOV";
}

TEST(FovRecapture, CameraIsStrapdownWideNotTelephoto) {
  RecaptureConfig cfg = strapdown();
  EXPECT_GE(cfg.fov_az_rad, 1.57);   // ≥ 90°
  EXPECT_LE(cfg.fov_az_rad, 2.10);   // ≤ 120°
}
