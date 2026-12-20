#include "cuas_core/fusion.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(Fusion, IgnoresWrongTrackId) {
  FusionFilter f;
  Designation d;
  d.track_id = 5;
  d.designated_at_s = 1.0;
  d.last_state.p = {10, 0, -10};
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 9;
  u.seq = 1;
  u.t_valid_s = 1.0;
  EXPECT_FALSE(f.ingest_uplink(u, 1.05));
}

TEST(Fusion, DropsStaleSeq) {
  FusionFilter f;
  Designation d;
  d.track_id = 5;
  d.designated_at_s = 1.0;
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 5;
  u.seq = 3;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.02;
  ASSERT_TRUE(f.ingest_uplink(u, 1.05));
  u.seq = 2;
  EXPECT_FALSE(f.ingest_uplink(u, 1.06));
}

TEST(Fusion, PredictsFromTvalid) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 10.0;
  d.last_state.p = {0, 0, -20};
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 1;
  u.seq = 1;
  u.t_valid_s = 10.0;
  u.t_sent_s = 10.04;
  u.state.p = {0, 0, -20};
  u.state.v = {20, 0, 0};
  u.covariance = Mat6::Identity();
  ASSERT_TRUE(f.ingest_uplink(u, 10.05));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  const auto out = f.update(10.20, own);
  ASSERT_TRUE(out.valid);
  EXPECT_NEAR(out.state.p.x(), 4.0, 1e-6);
  EXPECT_EQ(out.source, FusedSource::Uplink);
}

TEST(Fusion, SeekerAnglesKeepUplinkRange) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 1;
  u.seq = 1;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.0;
  u.state.p = {100, 0, -20};
  u.state.v = {-10, 0, 0};
  u.covariance = Mat6::Identity();
  ASSERT_TRUE(f.ingest_uplink(u, 1.02));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  SeekerMeasurement s;
  s.t_s = 1.02;
  s.locked = true;
  s.associated = true;
  s.associated_track_id = 1;
  s.az_rad = 0.2;
  s.el_rad = 0.0;
  s.range_m = 12.0;  // monocular cheat — must not become fused range
  f.ingest_seeker(s);
  const auto out = f.update(1.02, own);
  ASSERT_TRUE(out.valid);
  EXPECT_EQ(out.source, FusedSource::Fused);
  EXPECT_NEAR(out.range_m, 100.0, 2.0);
  EXPECT_GT(out.range_m, 50.0);
}

TEST(Fusion, NeverDropsUplinkWhenSeekerOnly) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 0.0;
  d.last_state.p = {80, 0, -20};
  f.set_designation(d);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  SeekerMeasurement s;
  s.t_s = 0.1;
  s.locked = true;
  s.associated = true;
  s.associated_track_id = 1;
  s.az_rad = 0.0;
  s.range_m = 5.0;
  f.ingest_seeker(s);
  const auto out = f.update(0.1, own);
  ASSERT_TRUE(out.valid);
  EXPECT_NE(out.source, FusedSource::Seeker);
  EXPECT_GT(out.range_m, 20.0);
}

TEST(Fusion, DropsMismatchedSeekerId) {
  FusionFilter f;
  Designation d;
  d.track_id = 42;
  d.designated_at_s = 1.0;
  d.last_state.p = {80, 0, -20};
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 42;
  u.seq = 1;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.0;
  u.state.p = {80, 0, -20};
  u.covariance = Mat6::Identity();
  ASSERT_TRUE(f.ingest_uplink(u, 1.02));
  SeekerMeasurement s;
  s.t_s = 1.02;
  s.locked = true;
  s.associated = true;
  s.associated_track_id = 99;
  s.az_rad = 1.0;
  s.range_m = 3.0;
  f.ingest_seeker(s);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  const auto out = f.update(1.02, own);
  EXPECT_EQ(out.source, FusedSource::Uplink);
}

TEST(Fusion, ImfNotNaiveRP) {
  Mat6 P = 10.0 * Mat6::Identity();
  const Mat6 Pu = 10.0 * Mat6::Identity();
  Mat6 naive = P;
  for (int i = 0; i < 20; ++i) {
    naive = FusionFilter::naive_independent_fuse(naive, Pu);
  }
  Vec6 x0 = Vec6::Zero();
  Vec6 x1 = Vec6::Zero();
  x1(0) = 0.05;
  const Mat6 Pnew = 8.0 * Mat6::Identity();  // slightly tighter → PD information increment
  Vec6 y_eq;
  Mat6 Y_eq;
  ASSERT_TRUE(FusionFilter::imf_equivalent(x0, P, x1, Pnew, &y_eq, &Y_eq));
  EXPECT_LT(naive(0, 0), 1.0);
  EXPECT_GT(Pu(0, 0) / naive(0, 0), 5.0);
}

TEST(Fusion, UplinkStale) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 1;
  u.seq = 1;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.0;
  f.ingest_uplink(u, 1.0);
  EXPECT_TRUE(f.uplink_fresh(1.1, 0.25));
  EXPECT_FALSE(f.uplink_fresh(1.5, 0.25));
}
