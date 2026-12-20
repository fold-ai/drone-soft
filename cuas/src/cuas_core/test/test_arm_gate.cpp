#include "cuas_core/arm_gate.hpp"

#include <gtest/gtest.h>

using namespace cuas;

static Designation good() {
  Designation d;
  d.track_id = 7;
  d.designated_at_s = 100.0;
  d.last_state.p = {200.0, 10.0, -40.0};
  d.last_state.v = {-15.0, 0.0, 0.0};
  d.covariance = Mat6::Identity();
  d.classification = Classification::Uas;
  d.engage_authorized = true;
  d.frame = Frame::Ned;
  return d;
}

TEST(ArmGate, RejectsMissing) {
  const auto r = evaluate_arm(std::nullopt, 7);
  EXPECT_FALSE(r.accepted);
}

TEST(ArmGate, AcceptsValid) {
  const auto r = evaluate_arm(good(), 7);
  EXPECT_TRUE(r.accepted);
}

TEST(ArmGate, RejectsTrackMismatch) {
  const auto r = evaluate_arm(good(), 99);
  EXPECT_FALSE(r.accepted);
}

TEST(ArmGate, RejectsBird) {
  auto d = good();
  d.classification = Classification::Bird;
  EXPECT_FALSE(designation_valid(d));
}

TEST(ArmGate, RejectsUnauthorized) {
  auto d = good();
  d.engage_authorized = false;
  EXPECT_FALSE(designation_valid(d));
}

TEST(ArmGate, RejectsZeroId) {
  auto d = good();
  d.track_id = 0;
  EXPECT_FALSE(designation_valid(d));
}
