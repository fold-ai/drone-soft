#include "cuas_core/canister.hpp"

#include <gtest/gtest.h>

using namespace cuas;

TEST(Canister, InitThenReadyWithoutHitl) {
  CanisterConfig cfg;
  cfg.t_init_s = 0.3;
  CanisterMachine m(cfg);
  CanisterInput in;
  in.t_s = 0.0;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::Init);
  in.t_s = 0.2;
  auto o = m.step(in);
  EXPECT_EQ(o.phase, CanisterPhase::Init);
  EXPECT_FALSE(o.airborne);
  in.t_s = 0.35;
  o = m.step(in);
  EXPECT_EQ(o.phase, CanisterPhase::Ready);
  EXPECT_TRUE(o.gps_ok);
  EXPECT_TRUE(o.att_ok);
  EXPECT_FALSE(o.hatch_open);
  EXPECT_FALSE(o.allow_offboard);
}

TEST(Canister, NoHatchWithoutDesignateDeadmanArm) {
  CanisterConfig cfg;
  cfg.t_init_s = 0.0;
  CanisterMachine m(cfg);
  CanisterInput in;
  in.t_s = 0.0;
  m.step(in);  // stowed → init
  in.t_s = 0.01;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::Ready);

  in.designated = true;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::Ready);
  in.deadman_ok = true;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::Ready);
  in.arm_requested = true;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::HatchOpen);
}

TEST(Canister, HatchEjectAirborneSequence) {
  CanisterConfig cfg;
  cfg.t_init_s = 0.0;
  cfg.t_hatch_s = 0.2;
  cfg.t_eject_s = 0.3;
  CanisterMachine m(cfg);
  CanisterInput in;
  in.t_s = 0.0;
  m.step(in);
  in.t_s = 0.01;
  m.step(in);
  in.designated = true;
  in.deadman_ok = true;
  in.arm_requested = true;
  in.t_s = 0.02;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::HatchOpen);
  in.t_s = 0.25;
  auto o = m.step(in);
  EXPECT_EQ(o.phase, CanisterPhase::Eject);
  EXPECT_TRUE(o.hatch_open);
  EXPECT_LT(o.eject_vd_mps, 0.0);
  EXPECT_FALSE(o.allow_offboard);
  in.t_s = 0.60;
  o = m.step(in);
  EXPECT_EQ(o.phase, CanisterPhase::Airborne);
  EXPECT_TRUE(o.airborne);
  EXPECT_TRUE(o.allow_offboard);
}

TEST(Canister, AbortLatchesFromReady) {
  CanisterConfig cfg;
  cfg.t_init_s = 0.0;
  CanisterMachine m(cfg);
  CanisterInput in;
  in.t_s = 0.0;
  m.step(in);
  in.t_s = 0.01;
  m.step(in);
  in.abort_latched = true;
  auto o = m.step(in);
  EXPECT_EQ(o.phase, CanisterPhase::Abort);
  EXPECT_FALSE(o.airborne);
  EXPECT_FALSE(o.allow_offboard);
}

TEST(Canister, InhibitBlocksLaunch) {
  CanisterConfig cfg;
  cfg.t_init_s = 0.0;
  CanisterMachine m(cfg);
  CanisterInput in;
  in.t_s = 0.0;
  m.step(in);
  in.t_s = 0.01;
  m.step(in);
  in.designated = true;
  in.deadman_ok = true;
  in.arm_requested = true;
  in.inhibit = true;
  EXPECT_EQ(m.step(in).phase, CanisterPhase::Ready);
}
