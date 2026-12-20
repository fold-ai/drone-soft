#include "cuas_core/bird_uas_discrim.hpp"

#include <gtest/gtest.h>

using namespace cuas;

namespace {

BirdUasObservation uas_2m(double t, double u, double v, double w = 45.0, double h = 45.0) {
  BirdUasObservation o;
  o.t_s = t;
  o.u = u;
  o.v = v;
  o.w = w;
  o.h = h;
  o.range_m = 80.0;
  o.fx = 1815.0;  // 45 px at 80 m → L ≈ 2.0 m
  o.speed_mps = 12.0;
  o.class_id = static_cast<uint8_t>(Classification::Uas);
  o.class_score = 0.92;
  o.p_uas = 0.90;
  o.p_bird = 0.08;
  o.p_person = 0.02;
  return o;
}

}  // namespace

TEST(BirdUasDiscrim, ApparentLengthMatchesGroup12Window) {
  EXPECT_NEAR(apparent_length_m(45.0, 45.0, 80.0, 1815.0), 1.98, 0.05);
  EXPECT_NEAR(apparent_length_m(12.0, 10.0, 80.0, 1815.0), 0.53, 0.05);  // small bird
  EXPECT_GT(box_aspect(80.0, 12.0), 6.0);
  EXPECT_NEAR(box_aspect(40.0, 40.0), 1.0, 1e-9);
}

TEST(BirdUasDiscrim, TwoMeterSquareUasLocks) {
  HandoverGates g;
  BirdUasDiscrim d;
  BirdUasVerdict v;
  for (int i = 0; i < 6; ++i) {
    v = d.update(uas_2m(0.025 * i, 320.0, 240.0), g);
  }
  EXPECT_TRUE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Uas);
  EXPECT_GE(v.length_m, 1.0);
  EXPECT_LE(v.length_m, 3.0);
}

TEST(BirdUasDiscrim, ThreeMeterEnvelopeStillLocks) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240, 68.0, 68.0);  // ~3.0 m at 80 m
  BirdUasVerdict v;
  for (int i = 0; i < 5; ++i) {
    o.t_s = 0.025 * i;
    v = d.update(o, g);
  }
  EXPECT_TRUE(v.may_lock) << v.reason;
  EXPECT_NEAR(v.length_m, 3.0, 0.15);
}

TEST(BirdUasDiscrim, ClassHeadBirdNeverLocks) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240);
  o.class_id = static_cast<uint8_t>(Classification::Bird);
  o.p_uas = 0.10;
  o.p_bird = 0.88;
  BirdUasVerdict v;
  for (int i = 0; i < 8; ++i) {
    o.t_s = 0.025 * i;
    v = d.update(o, g);
  }
  EXPECT_FALSE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Bird);
}

TEST(BirdUasDiscrim, HighBirdScoreBlocksEvenIfArgmaxUas) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240);
  o.class_id = static_cast<uint8_t>(Classification::Uas);
  o.p_uas = 0.55;
  o.p_bird = 0.40;  // > class_bird_max 0.30
  BirdUasVerdict v = d.update(o, g);
  EXPECT_FALSE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Bird);
}

TEST(BirdUasDiscrim, SmallBirdSizedKinematicsRejectUasLabel) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240, 8.0, 7.0);  // L ≈ 0.35 m
  o.p_uas = 0.95;
  o.p_bird = 0.02;
  BirdUasVerdict v;
  for (int i = 0; i < 6; ++i) {
    o.t_s = 0.025 * i;
    v = d.update(o, g);
  }
  EXPECT_FALSE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Bird);
  EXPECT_LT(v.length_m, 1.0);
}

TEST(BirdUasDiscrim, ElongatedAspectIsBirdLike) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240, 90.0, 12.0);  // wingspan-like
  BirdUasVerdict v;
  for (int i = 0; i < 5; ++i) {
    o.t_s = 0.025 * i;
    v = d.update(o, g);
  }
  EXPECT_FALSE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Bird);
}

TEST(BirdUasDiscrim, JerkyTrackIsBirdLikeNoWingbeat) {
  HandoverGates g;
  BirdUasDiscrim d;
  BirdUasVerdict v;
  for (int i = 0; i < 8; ++i) {
    const double du = (i % 2 == 0) ? 18.0 : -18.0;
    v = d.update(uas_2m(0.025 * i, 320.0 + du, 240.0 - du), g);
  }
  EXPECT_FALSE(v.may_lock);
  EXPECT_EQ(v.fused_class, Classification::Bird);
  EXPECT_LT(v.score_smooth, g.smoothness_min);
}

TEST(BirdUasDiscrim, PersonNeverLocks) {
  HandoverGates g;
  BirdUasDiscrim d;
  auto o = uas_2m(0, 320, 240, 40, 80);
  o.class_id = static_cast<uint8_t>(Classification::Person);
  o.p_uas = 0.05;
  o.p_bird = 0.05;
  o.p_person = 0.9;
  EXPECT_FALSE(d.update(o, g).may_lock);
  EXPECT_EQ(d.update(o, g).fused_class, Classification::Person);
}

TEST(HandoverGates, Group12SizeDefaults) {
  HandoverGates g;
  EXPECT_DOUBLE_EQ(g.target_size_m_min, 1.0);
  EXPECT_DOUBLE_EQ(g.target_size_m_max, 3.0);
  EXPECT_DOUBLE_EQ(g.target_size_m_default, 2.0);
  EXPECT_DOUBLE_EQ(g.class_bird_max, 0.30);
  EXPECT_DOUBLE_EQ(g.class_uas_min, 0.70);
}
