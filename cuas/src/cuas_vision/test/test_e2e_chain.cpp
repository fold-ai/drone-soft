#include "cuas_core/arm_gate.hpp"
#include "cuas_core/fusion.hpp"
#include "cuas_core/geofence.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/point_mass.hpp"
#include "cuas_vision/frame_source.hpp"
#include "cuas_vision/pipeline.hpp"

#include <gtest/gtest.h>

using namespace cuas;
using namespace cuas_vision;

namespace {

PipelineConfig e2e_pipe_cfg(const CameraModel& cam) {
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 80.0;
  cfg.handover.min_range_m = 1.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.12;
  cfg.handover.sigma_px = 16.0;
  cfg.gates.target_size_m_default = 2.0;
  cfg.gates.q_lock_min = 0.2;
  cfg.gates.seeker_confirm_m = 3;
  cfg.gates.seeker_confirm_n = 5;
  cfg.lock.min_conf = 0.15f;
  cfg.lock.min_box_area_px = 16.f;
  cfg.lock.min_box_side_px = 4.f;
  cfg.lock.lock_quality_min = 0.15f;
  cfg.lock.associate_conf_min = 0.10f;
  return cfg;
}

}  // namespace

TEST(E2eSil, DesignateUplinkMidcourseVisionLockNotBirdFovRecapture) {
  const auto cam = CameraModel::from_fov(640, 480, 1.745, 1.22);
  EXPECT_DOUBLE_EQ(clamp_drone_wingspan_m(0.4), 1.0);
  EXPECT_DOUBLE_EQ(clamp_drone_wingspan_m(2.0), 2.0);
  EXPECT_DOUBLE_EQ(clamp_drone_wingspan_m(4.0), 3.0);

  VisionPipeline pipe(std::make_unique<BlobUasDetector>(8), e2e_pipe_cfg(cam));
  SyntheticScene scene(cam, 2.0);
  SyntheticActors actors;
  actors.drone_wingspan_m = clamp_drone_wingspan_m(2.0);
  actors.drone_visible = true;
  actors.bird_enabled = true;
  actors.bird_wingspan_m = 0.90;
  actors.bird_az_offset_rad = 0.42;

  ModeConfig mcfg;
  mcfg.t_coast_s = 2.0;
  mcfg.uplink_stale_s = 0.25;
  mcfg.r_seeker_m = 80.0;
  mcfg.r_seeker_min_m = 1.0;
  mcfg.min_seeker_quality = 0.2;
  mcfg.t_coast_seeker_fallback_s = 0.80;
  mcfg.t_acq_window_s = 2.0;
  ModeMachine mm(mcfg);
  FusionFilter fusion;
  Geofence fence(GeofenceConfig{});
  PointMass3Dof own_dyn;
  own_dyn.state.p = {0, 0, -5};
  PointMass3Dof tgt_dyn;
  tgt_dyn.state.p = {28, 0.3, -7};
  tgt_dyn.state.v = {-3, 0, 0};
  GuidanceConfig gcfg;
  gcfg.v_max_mps = 30.0;
  gcfg.r_seeker_m = 80.0;

  Designation d;
  d.track_id = 42;
  d.designated_at_s = 0.01;
  d.last_state = tgt_dyn.state;
  d.covariance = Mat6::Identity();
  d.classification = Classification::Uas;
  d.engage_authorized = true;
  ASSERT_TRUE(evaluate_arm(d, 42).accepted);
  fusion.set_designation(d);

  HandoverGates gates;
  gates.r_seeker_lock_m = 80.0;
  gates.r_seeker_min_m = 1.0;
  gates.he_max_rad = 0.8;
  gates.closing_mps_min = 0.5;

  enum class Phase { Climb, HoldLock, FovLost, Recapture };
  Phase phase = Phase::Climb;
  int terminal_hold = 0;
  bool saw_midcourse = false;
  bool saw_terminal = false;
  bool saw_coast = false;
  bool saw_reacquire = false;
  bool recaptured = false;
  bool locked_bird = false;
  bool designated_step = false;
  FusionOutput last_fused;
  uint32_t seq = 0;
  const double dt = 0.025;

  for (int i = 0; i < 480 && !recaptured; ++i) {
    const double t = dt * static_cast<double>(i);
    Ownship own;
    own.valid = true;
    own.t_s = t;
    own.state = own_dyn.state;
    own.yaw_rad = own_dyn.yaw;

    TrackUpdate u;
    u.track_id = 42;
    u.seq = ++seq;
    u.t_valid_s = t - 0.04;
    u.t_sent_s = t - 0.01;
    u.state = cv_predict(tgt_dyn.state, -0.04);
    u.covariance = Mat6::Identity();
    u.quality = TrackQuality::Confirmed;
    u.classification = Classification::Uas;
    u.engage_authorized = true;
    fusion.ingest_uplink(u, t);

    PredLos cue = last_fused.valid ? predict_los(own, last_fused.state, 42)
                                   : predict_los(own, tgt_dyn.state, 42);
    const auto sm = pipe.process(scene.render(own, tgt_dyn.state, actors), t, cue, true);
    if (sm.locked && sm.classification == Classification::Bird) {
      locked_bird = true;
    }
    fusion.ingest_seeker(sm);
    const auto fused = fusion.update(t, own, mm.mode());
    last_fused = fused;

    if (!designated_step) {
      ModeInput boot;
      boot.t_s = t;
      boot.has_valid_designation = true;
      mm.step(boot);
      designated_step = true;
    }

    ModeInput in;
    in.t_s = t;
    in.has_valid_designation = true;
    in.arm_takeoff_granted = true;
    in.uplink_fresh = fusion.uplink_fresh(t, mcfg.uplink_stale_s);
    in.seeker_lock = sm.locked && sm.associated && sm.associated_track_id == 42 &&
                     sm.classification == Classification::Uas;
    in.seeker_range_m = fused.range_m;
    in.seeker_quality = sm.quality;
    in.geofence_ok = fence.contains(own.state.p);
    in.intercept_in_fence = !fused.valid || fence.contains(fused.state.p);
    in.class_bird = sm.classification == Classification::Bird;
    in.class_person = sm.classification == Classification::Person;
    in.class_uas = !in.class_bird && !in.class_person;
    in.seeker_ambiguous = sm.ambiguous;
    in.range_m = fused.range_m;
    in.capture_ok = pn_capture_ok(own, fused, gates);
    in.fusion_ok = fused.valid && fused.quality_ok;
    in.predicted_miss_inside_envelope = fused.valid && fused.predicted_miss_m < gcfg.r_eff_m;
    const auto mo = mm.step(in);

    if (mo.mode == Mode::Midcourse) {
      saw_midcourse = true;
    }
    if (mo.mode == Mode::Terminal || mo.mode == Mode::EngageWindow) {
      saw_terminal = true;
      if (phase == Phase::Climb) {
        phase = Phase::HoldLock;
      } else if (phase == Phase::Recapture || (phase == Phase::FovLost && saw_reacquire)) {
        recaptured = true;
      }
    }
    if (mo.mode == Mode::CoastSeeker) {
      saw_coast = true;
    }
    if (mo.mode == Mode::Reacquire) {
      saw_reacquire = true;
      actors.drone_visible = true;
      phase = Phase::Recapture;
    }

    if (phase == Phase::HoldLock) {
      ++terminal_hold;
      if (terminal_hold >= 8) {
        actors.drone_visible = false;
        phase = Phase::FovLost;
      }
    }

    if (mo.allow_offboard) {
      const auto cmd = compute_guidance(own, fused, gcfg, mo.mode, sm.locked ? &sm : nullptr);
      if (cmd.valid) {
        own_dyn.step(dt, cmd.vel_ned, cmd.accel_ned, 0.4, gcfg.v_max_mps, gcfg.a_max_mps2);
      }
    }
    tgt_dyn.state = cv_predict(tgt_dyn.state, dt);
  }

  EXPECT_TRUE(saw_midcourse);
  EXPECT_TRUE(saw_terminal);
  EXPECT_TRUE(saw_coast);
  EXPECT_TRUE(saw_reacquire);
  EXPECT_TRUE(recaptured);
  EXPECT_FALSE(locked_bird);
}
