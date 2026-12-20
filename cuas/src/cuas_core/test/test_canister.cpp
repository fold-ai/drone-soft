#include "cuas_core/canister.hpp"
#include "cuas_core/seeker_interface.hpp"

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

TEST(Canister, SeekerLockFailClosedUntilAirborne) {
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::Stowed));
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::Init));
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::Ready));
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::HatchOpen));
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::Eject));
  EXPECT_FALSE(canister_allows_seeker_lock(CanisterPhase::Abort));
  EXPECT_TRUE(canister_allows_seeker_lock(CanisterPhase::Airborne));

  EXPECT_FALSE(canister_allows_seeker_lock(false, false));
  EXPECT_FALSE(canister_allows_seeker_lock(true, false));   // hatch open, still in tube
  EXPECT_FALSE(canister_allows_seeker_lock(false, true));   // inconsistent flags
  EXPECT_TRUE(canister_allows_seeker_lock(true, true));

  SeekerMeasurement m;
  m.locked = true;
  m.associated = true;
  m.associated_track_id = 42;
  m.quality = 0.95;
  m.confirm_hits = 3;
  m.in_fov = true;
  apply_tube_fov_lock_gate(m, canister_allows_seeker_lock(CanisterPhase::Ready));
  EXPECT_FALSE(m.locked);
  EXPECT_FALSE(m.associated);
  EXPECT_EQ(m.associated_track_id, 0u);
  EXPECT_DOUBLE_EQ(m.quality, 0.0);
  EXPECT_EQ(m.confirm_hits, 0);
  EXPECT_FALSE(m.in_fov);

  m.locked = true;
  m.associated = true;
  m.associated_track_id = 42;
  m.quality = 0.95;
  apply_tube_fov_lock_gate(m, canister_allows_seeker_lock(CanisterPhase::HatchOpen));
  EXPECT_FALSE(m.locked);
  apply_tube_fov_lock_gate(m, canister_allows_seeker_lock(CanisterPhase::Airborne));
  m.locked = true;
  apply_tube_fov_lock_gate(m, true);
  EXPECT_TRUE(m.locked);
}

TEST(Canister, MockSeekerNoLockWhileTubeFovOccluded) {
  MockEoIrConfig cfg;
  cfg.lock_range_m = 80.0;
  cfg.tube_fov_clear = false;
  MockEoIrSeeker blocked(cfg);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -1};
  KinematicState tgt;
  tgt.p = {20, 0, -7};
  EXPECT_FALSE(blocked.sample(0.1, own, tgt).locked);

  cfg.tube_fov_clear = true;
  MockEoIrSeeker clear(cfg);
  EXPECT_TRUE(clear.sample(0.1, own, tgt).locked);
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
