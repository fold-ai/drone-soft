#include "cuas_core/fusion.hpp"
#include "cuas_core/kinematics.hpp"

#include <gtest/gtest.h>
#include <limits>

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
  s.az_rad = 0.03;  // in χ² gate; 0.2 rad would be clutter and fail-closed
  s.el_rad = 0.0;
  s.quality = 0.9;
  s.range_m = 12.0;  // monocular cheat — must not become fused range
  f.ingest_seeker(s);
  const auto out = f.update(1.02, own);
  ASSERT_TRUE(out.valid);
  EXPECT_EQ(out.source, FusedSource::Fused);
  EXPECT_NEAR(out.range_m, 100.0, 2.0);
  EXPECT_GT(out.range_m, 50.0);
  EXPECT_TRUE(out.quality_ok);
  EXPECT_LT(out.nis_seeker, 9.21);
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

namespace {

TrackUpdate mk_uplink(uint32_t seq, double t, const KinematicState& s) {
  TrackUpdate u;
  u.track_id = 1;
  u.seq = seq;
  u.t_valid_s = t;
  u.t_sent_s = t;
  u.state = s;
  u.covariance = Mat6::Identity();
  u.quality = TrackQuality::Confirmed;
  return u;
}

SeekerMeasurement mk_seeker(double t, double az, double el, double q = 0.9) {
  SeekerMeasurement s;
  s.t_s = t;
  s.locked = true;
  s.associated = true;
  s.associated_track_id = 1;
  s.az_rad = az;
  s.el_rad = el;
  s.quality = q;
  return s;
}

}  // namespace

TEST(Fusion, Chi2RejectsClutterOffLos) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  d.last_state.p = {100, 0, -20};
  d.covariance = Mat6::Identity();
  f.set_designation(d);
  KinematicState st;
  st.p = {100, 0, -20};
  st.v = {-10, 0, 0};
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(1, 1.0, st), 1.02));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  auto out = f.update(1.02, own);
  ASSERT_TRUE(out.valid);
  const double y0 = out.state.p.y();

  f.ingest_seeker(mk_seeker(1.03, 0.15, 0.0));  // ~8.6° clutter
  out = f.update(1.03, own);
  ASSERT_TRUE(out.valid);
  EXPECT_TRUE(out.seeker_gated);
  EXPECT_GT(out.nis_seeker, 9.21);
  EXPECT_EQ(out.source, FusedSource::Uplink);
  EXPECT_NEAR(out.state.p.y(), y0, 3.0);  // track did not jump onto clutter
  EXPECT_NEAR(out.range_m, 100.0, 5.0);
}

TEST(Fusion, ImfOncePerPacketDoesNotCollapseP) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 0.0;
  d.last_state.p = {80, 0, -20};
  d.covariance = 4.0 * Mat6::Identity();
  f.set_designation(d);
  KinematicState st;
  st.p = {80, 0, -20};
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(1, 0.0, st), 0.02));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  auto out = f.update(0.02, own);
  ASSERT_TRUE(out.valid);
  const double p00 = out.covariance(0, 0);
  for (int i = 1; i < 20; ++i) {
    out = f.update(0.02 + 0.02 * i, own);  // same seq — predict only
  }
  // Naive R=P every 20 ms would drive P toward 0. IMF must not.
  EXPECT_GT(out.covariance(0, 0), 0.2);
  EXPECT_GT(out.covariance(0, 0) / 1e-3, 1.0);
  Mat6 naive = 4.0 * Mat6::Identity();
  const Mat6 Pu = 4.0 * Mat6::Identity();
  for (int i = 0; i < 20; ++i) {
    naive = FusionFilter::naive_independent_fuse(naive, Pu);
  }
  EXPECT_LT(naive(0, 0), 0.3);
  EXPECT_GT(out.covariance(0, 0), naive(0, 0) * 5.0);
  (void)p00;
}

TEST(Fusion, FailClosedOnHostileFasterThan800Kmh) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  d.last_state.p = {200, 0, -40};
  f.set_designation(d);
  KinematicState st;
  st.p = {200, 0, -40};
  st.v = {kmh_to_mps(1200.0), 0, 0};  // glint / diverged
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(1, 1.0, st), 1.02));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  const auto out = f.update(1.02, own);
  EXPECT_FALSE(out.valid);
  EXPECT_FALSE(out.quality_ok);
}

TEST(Fusion, FastHostile200KmhHandoverHolds) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 0.0;
  const double vt = kmh_to_mps(200.0);
  d.last_state.p = {400, 0, -40};
  d.last_state.v = {-vt, 0, 0};
  d.covariance = 4.0 * Mat6::Identity();
  f.set_designation(d);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.state.v = {kInterceptorCruiseMps, 0, 0};
  KinematicState st = d.last_state;
  bool fused = false;
  for (int i = 0; i < 40; ++i) {
    const double t = 0.05 * i;
    st = cv_predict(d.last_state, t);
    ASSERT_TRUE(f.ingest_uplink(mk_uplink(static_cast<uint32_t>(i + 1), t, st), t + 0.01));
    double az = 0, el = 0;
    az_el_from_los(st.p - own.state.p, az, el);
    f.ingest_seeker(mk_seeker(t + 0.01, az, el));
    const auto out = f.update(t + 0.02, own, Mode::Midcourse);
    ASSERT_TRUE(out.valid) << i;
    EXPECT_TRUE(out.quality_ok) << i;
    EXPECT_LT(out.nis_seeker, 9.21);
    EXPECT_NEAR(out.state.v.x(), -vt, 15.0);
    if (out.source == FusedSource::Fused) {
      fused = true;
    }
  }
  EXPECT_TRUE(fused);
}

TEST(Fusion, CovarianceIntersectionFallback) {
  Vec6 xa = Vec6::Zero();
  xa(0) = 1.0;
  Vec6 xb = Vec6::Zero();
  xb(0) = -1.0;
  const Mat6 Pa = 9.0 * Mat6::Identity();
  const Mat6 Pb = 1.0 * Mat6::Identity();
  Vec6 xc;
  Mat6 Pc;
  ASSERT_TRUE(FusionFilter::covariance_intersection(xa, Pa, xb, Pb, &xc, &Pc));
  EXPECT_LT(xc(0), 0.0);  // pulled toward the tighter (xb) track
  EXPECT_LT(Pc(0, 0), 9.0);
  EXPECT_GE(Pc(0, 0), 1.0);
  const Mat6 naive = FusionFilter::naive_independent_fuse(Pa, Pb);
  EXPECT_GT(Pc(0, 0) + 1e-9, naive(0, 0));  // CI is conservative vs assuming independence
}

TEST(Fusion, FailClosedOnNonfiniteSeekerAngles) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  d.last_state.p = {80, 0, -20};
  d.covariance = 4.0 * Mat6::Identity();
  f.set_designation(d);
  KinematicState st;
  st.p = {80, 0, -20};
  st.v = {-10, 0, 0};
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(1, 1.0, st), 1.02));
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  ASSERT_TRUE(f.update(1.02, own).quality_ok);

  SeekerMeasurement nan_s;
  nan_s.t_s = 1.03;
  nan_s.locked = true;
  nan_s.associated = true;
  nan_s.associated_track_id = 1;
  nan_s.az_rad = std::numeric_limits<double>::quiet_NaN();
  nan_s.el_rad = 0.0;
  nan_s.quality = 0.9;
  for (int i = 0; i < 3; ++i) {
    nan_s.t_s = 1.03 + 0.02 * i;
    f.ingest_seeker(nan_s);
    f.update(nan_s.t_s, own, Mode::Terminal);
  }
  const auto out = f.update(1.10, own, Mode::Terminal);
  EXPECT_TRUE(out.seeker_gated);
  EXPECT_FALSE(out.quality_ok);
}

TEST(Fusion, TerminalInflatesUplinkKeepsSeeker) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 0.0;
  d.last_state.p = {80, 0, -20};
  d.covariance = 4.0 * Mat6::Identity();
  f.set_designation(d);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState st;
  st.p = {80, 0, -20};
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(1, 0.0, st), 0.02));
  f.ingest_seeker(mk_seeker(0.02, 0.0, 0.0));
  auto out = f.update(0.02, own, Mode::Terminal);
  ASSERT_TRUE(out.valid);
  EXPECT_TRUE(out.quality_ok);
  st.p = {80, 8, -20};  // uplink jumps 8 m east — clutter-like radar
  st.v = {0, 40, 0};
  ASSERT_TRUE(f.ingest_uplink(mk_uplink(2, 0.05, st), 0.07));
  f.ingest_seeker(mk_seeker(0.07, 0.0, 0.0));
  out = f.update(0.07, own, Mode::Terminal);
  ASSERT_TRUE(out.valid);
  EXPECT_LT(std::abs(out.state.p.y()), 6.0);  // seeker angles still own the cross-track
}
