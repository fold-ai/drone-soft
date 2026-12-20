#include "cuas_core/lock_acceptance.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(LockAcceptance, DefaultsMatchDroneSoftGates) {
  LockAcceptance a;
  EXPECT_FLOAT_EQ(a.min_conf, 0.45f);
  EXPECT_FLOAT_EQ(a.min_box_area_px, 64.f);
  EXPECT_FLOAT_EQ(a.min_box_side_px, 6.f);
  EXPECT_FLOAT_EQ(a.max_box_area_frac, 0.85f);
  EXPECT_EQ(a.confirm_hits, 3u);
  EXPECT_FLOAT_EQ(a.lock_quality_min, 0.6f);
  EXPECT_FLOAT_EQ(a.t_coast_s, 0.5f);
}

TEST(LockAcceptance, UasPassesBirdPersonDoNotLock) {
  LockAcceptance a;
  EXPECT_TRUE(a.acceptAutoBox(LockAcceptance::kUas, 0.9f, 12.f, 10.f, 640, 480));
  EXPECT_FALSE(a.acceptAutoBox(LockAcceptance::kBird, 0.99f, 12.f, 10.f, 640, 480));
  EXPECT_FALSE(a.acceptAutoBox(LockAcceptance::kPerson, 0.99f, 40.f, 80.f, 640, 480));
}

TEST(LockAcceptance, RejectsLowConfTinyAndFullFrame) {
  LockAcceptance a;
  EXPECT_FALSE(a.acceptAutoBox(LockAcceptance::kUas, 0.20f, 12.f, 10.f, 640, 480));
  EXPECT_FALSE(a.acceptAutoBox(LockAcceptance::kUas, 0.9f, 4.f, 4.f, 640, 480));
  EXPECT_FALSE(a.geometryOk(640.f, 480.f, 640, 480));
}

TEST(LockAcceptance, NotShahedTaxonomy) {
  LockAcceptance a;
  // class 0 is Unknown, not shahed_136 — must not lock.
  EXPECT_FALSE(a.classAllowedForLock(static_cast<uint8_t>(Classification::Unknown)));
  EXPECT_TRUE(a.classAllowedForLock(static_cast<uint8_t>(Classification::Uas)));
}

TEST(LockAcceptance, Group1And2BoxScaleNotBird) {
  LockAcceptance a;
  const float fx = 1818.f;
  const float range = 80.f;
  const float span_1m = fx * 1.0f / range;
  const float span_3m = fx * 3.0f / range;
  const float span_bird = fx * 0.25f / range;
  EXPECT_TRUE(a.sizeClassOk(span_1m, span_1m, range, fx));
  EXPECT_TRUE(a.sizeClassOk(span_3m, span_3m * 1.1f, range, fx));
  EXPECT_FALSE(a.sizeClassOk(span_bird, span_bird, range, fx));
  EXPECT_TRUE(a.acceptAutoBox(LockAcceptance::kUas, 0.9f, span_1m, span_1m, 640, 480, range, fx));
  EXPECT_TRUE(a.acceptAutoBox(LockAcceptance::kUas, 0.9f, span_3m, span_3m, 640, 480, range, fx));
  EXPECT_FALSE(a.acceptAutoBox(LockAcceptance::kUas, 0.9f, span_bird, span_bird, 640, 480, range, fx));
}
