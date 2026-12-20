#include "cuas_core/arm_gate.hpp"
#include "cuas_core/fusion.hpp"
#include "cuas_core/geofence.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/point_mass.hpp"
#include "cuas_core/seeker_interface.hpp"

#include <algorithm>
#include <gtest/gtest.h>

using namespace cuas;

namespace {

struct Sil {
  ModeMachine mm;
  FusionFilter fusion;
  Geofence fence;
  MockEoIrSeeker seeker;
  PointMass3Dof own_dyn;
  PointMass3Dof tgt_dyn;
  GuidanceConfig gcfg;
  ModeConfig mcfg;
  std::optional<Designation> des;
  bool armed = false;
  bool tracks = true;
  bool seeker_enable = false;
  double uplink_delay_s = 0.04;
  uint32_t seq = 0;
  Mode last = Mode::Idle;
  std::string last_reason;

  Sil() {
    mcfg.t_coast_s = 0.45;
    mcfg.uplink_stale_s = 0.2;
    mcfg.r_seeker_m = 45.0;
    mcfg.r_seeker_min_m = 1.0;
    mcfg.min_seeker_quality = 0.5;
    mm = ModeMachine(mcfg);
    own_dyn.state.p = {0, 0, -10};
    tgt_dyn.state.p = {70, 2, -18};
    tgt_dyn.state.v = {-12, 0, 0};
    GeofenceConfig fc;
    fc.radius_h_m = 400.0;
    fence = Geofence(fc);
    MockEoIrConfig sc;
    sc.lock_range_m = 45.0;
    seeker = MockEoIrSeeker(sc);
  }

  void designate() {
    Designation d;
    d.track_id = 42;
    d.designated_at_s = 0.01;
    d.last_state = tgt_dyn.state;
    d.covariance = Mat6::Identity();
    d.classification = Classification::Uas;
    d.engage_authorized = true;
    des = d;
    fusion.set_designation(d);
  }

  ModeOutput tick(double t, double dt) {
    Ownship own;
    own.valid = true;
    own.t_s = t;
    own.state = own_dyn.state;
    own.yaw_rad = own_dyn.yaw;

    if (tracks && des) {
      TrackUpdate u;
      u.track_id = 42;
      u.seq = ++seq;
      u.t_valid_s = t - uplink_delay_s;
      u.t_sent_s = t - 0.01;
      u.state = cv_predict(tgt_dyn.state, -uplink_delay_s);
      u.covariance = Mat6::Identity();
      u.quality = TrackQuality::Confirmed;
      u.classification = Classification::Uas;
      u.engage_authorized = true;
      fusion.ingest_uplink(u, t);
    }

    std::optional<KinematicState> truth = tgt_dyn.state;
    SeekerMeasurement sm{};
    if (seeker_enable) {
      sm = seeker.sample(t, own, truth);
      sm.associated = sm.locked;
      sm.associated_track_id = sm.locked ? 42 : 0;
      sm.range_valid = false;  // mock geometry is not a fire-range source
      fusion.ingest_seeker(sm);
    } else {
      fusion.ingest_seeker(SeekerMeasurement{});
    }

    const auto fused = fusion.update(t, own, last);
    ModeInput in;
    in.t_s = t;
    in.has_valid_designation = des && designation_valid(*des);
    in.arm_takeoff_granted = armed;
    in.uplink_fresh = fusion.uplink_fresh(t, mcfg.uplink_stale_s);
    in.seeker_lock = sm.locked;
    in.seeker_range_m = sm.range_m;
    in.seeker_quality = sm.quality;
    in.geofence_ok = fence.contains(own.state.p);
    in.intercept_in_fence = fused.valid ? fence.contains(fused.state.p) : true;
    in.predicted_miss_inside_envelope =
        fused.valid && (fused.predicted_miss_m < gcfg.r_eff_m || fused.range_m <= gcfg.r_eff_m);
    in.range_m = fused.range_m;
    HandoverGates gates;
    gates.r_seeker_lock_m = mcfg.r_seeker_m;
    gates.r_seeker_min_m = mcfg.r_seeker_min_m;
    in.capture_ok = pn_capture_ok(own, fused, gates);
    in.fusion_ok = fused.valid && fused.quality_ok;
    in.class_uas = sm.classification != Classification::Bird &&
                   sm.classification != Classification::Person;
    in.class_bird = sm.classification == Classification::Bird;
    in.class_person = sm.classification == Classification::Person;
    auto mo = mm.step(in);
    last = mo.mode;
    last_reason = mo.reason;

    GuidanceCommand cmd;
    if (mo.mode == Mode::Idle) {
      cmd.valid = false;
    } else if (!mo.allow_offboard) {
      cmd.valid = false;
    } else if (mo.rtb) {
      cmd = rtb_command(own, Vec3::Zero(), gcfg);
    } else if (mo.mode == Mode::Designated) {
      cmd = hover_at(own, {0, 0, gcfg.cruise_alt_down_m}, gcfg);
    } else {
      cmd = compute_guidance(own, fused, gcfg, mo.mode, sm.locked ? &sm : nullptr);
    }
    if (cmd.valid) {
      own_dyn.step(dt, cmd.vel_ned, cmd.accel_ned, 0.4, gcfg.v_max_mps, gcfg.a_max_mps2);
    }
    tgt_dyn.state = cv_predict(tgt_dyn.state, dt);
    return mo;
  }
};

}  // namespace

TEST(SilScenarios, NoFlyWithoutDesignation) {
  Sil s;
  const auto arm = evaluate_arm(s.des, 42);
  EXPECT_FALSE(arm.accepted);
  auto o = s.tick(0.0, 0.02);
  EXPECT_EQ(o.mode, Mode::Idle);
  EXPECT_FALSE(o.allow_offboard);
  s.armed = true;
  o = s.tick(0.02, 0.02);
  EXPECT_EQ(o.mode, Mode::Idle);
  EXPECT_FALSE(o.allow_offboard);
}

TEST(SilScenarios, MidcourseOnUplink) {
  Sil s;
  s.tgt_dyn.state.p = {90, 5, -20};
  s.tgt_dyn.state.v = {0, 12, 0};
  s.designate();
  EXPECT_TRUE(evaluate_arm(s.des, 42).accepted);
  s.tick(0.0, 0.02);
  s.armed = true;
  Mode seen = Mode::Idle;
  for (int i = 1; i < 120; ++i) {
    const auto o = s.tick(0.02 * i, 0.02);
    if (o.mode == Mode::Midcourse) {
      seen = o.mode;
    }
  }
  EXPECT_EQ(seen, Mode::Midcourse);
  EXPECT_GT(s.own_dyn.state.p.head<2>().norm(), 2.0);
}

TEST(SilScenarios, HandoverToSeeker) {
  Sil s;
  s.designate();
  s.seeker_enable = true;
  s.tick(0.0, 0.02);
  s.armed = true;
  bool terminal = false;
  for (int i = 1; i < 250; ++i) {
    const auto o = s.tick(0.02 * i, 0.02);
    if (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow) {
      terminal = true;
      break;
    }
  }
  EXPECT_TRUE(terminal);
}

TEST(SilScenarios, UplinkDropoutAbortsWithoutSeeker) {
  Sil s;
  s.mcfg.t_coast_s = 0.3;
  s.mm = ModeMachine(s.mcfg);
  s.designate();
  s.tick(0.0, 0.02);
  s.armed = true;
  for (int i = 1; i < 20; ++i) {
    s.tick(0.02 * i, 0.02);
  }
  s.tracks = false;
  bool aborted = false;
  for (int i = 20; i < 80; ++i) {
    const auto o = s.tick(0.02 * i, 0.02);
    if (o.mode == Mode::Abort || o.mode == Mode::Rtb) {
      aborted = true;
      break;
    }
  }
  EXPECT_TRUE(aborted);
}

TEST(SilScenarios, TenKmUplinkLatencyStaysMidcourse) {
  Sil s;
  s.mcfg.r_seeker_m = 400.0;
  s.mcfg.uplink_stale_s = 0.5;
  s.mm = ModeMachine(s.mcfg);
  GeofenceConfig fc;
  fc.radius_h_m = 20000.0;
  fc.z_down_min = -400.0;
  s.fence = Geofence(fc);
  s.gcfg.v_max_mps = 80.0;
  s.tgt_dyn.state.p = {10000.0, 30.0, -80.0};
  s.tgt_dyn.state.v = {-40.0, 0.0, 0.0};
  s.uplink_delay_s = 0.08;  // 10 km-class radio delay still predicted from t_valid
  s.seeker_enable = true;
  s.designate();
  s.tick(0.0, 0.02);
  s.armed = true;
  Mode last = Mode::Idle;
  for (int i = 1; i < 80; ++i) {
    last = s.tick(0.02 * i, 0.02).mode;
  }
  EXPECT_EQ(last, Mode::Midcourse);
  Ownship own;
  own.valid = true;
  own.state = s.own_dyn.state;
  const auto fused = s.fusion.update(1.58, own);
  ASSERT_TRUE(fused.valid);
  EXPECT_GT(fused.range_m, 9000.0);
  EXPECT_EQ(fused.source, FusedSource::Uplink);
}

TEST(SilScenarios, RadarMidcourseThenSeekerImpactNypdSpeeds) {
  Sil s;
  s.mcfg.r_seeker_m = 400.0;
  s.mcfg.r_seeker_lock_m = 400.0;
  s.mcfg.r_seeker_min_m = 25.0;
  s.mcfg.r_engage_m = 25.0;
  s.mcfg.r_eff_m = 8.0;
  s.mcfg.min_seeker_quality = 0.5;
  s.mm = ModeMachine(s.mcfg);
  s.gcfg.v_min_mps = kInterceptorVMinMps;
  s.gcfg.v_max_mps = kInterceptorVMaxMps;
  s.gcfg.r_eff_m = 8.0;
  s.gcfg.r_engage_m = 25.0;
  s.gcfg.r_seeker_m = 400.0;
  GeofenceConfig fc;
  fc.radius_h_m = 2000.0;
  fc.z_down_min = -400.0;
  s.fence = Geofence(fc);
  MockEoIrConfig sc;
  sc.lock_range_m = 400.0;
  sc.min_range_m = 0.5;
  sc.gimbal_slaved = true;
  s.seeker = MockEoIrSeeker(sc);
  s.own_dyn.state.p = {0.0, 0.0, -80.0};
  s.own_dyn.state.v = {kInterceptorCruiseMps, 0.0, 0.0};
  s.tgt_dyn.state.p = {1600.0, 12.0, -80.0};
  s.tgt_dyn.state.v = {-kmh_to_mps(200.0), 0.0, 0.0};
  s.seeker_enable = true;
  s.designate();
  s.tick(0.0, 0.02);
  s.armed = true;

  bool saw_midcourse = false;
  bool saw_handover = false;
  bool fire_ok = false;
  double min_range = 1e9;
  Mode last = Mode::Idle;
  const char* last_gnc = "none";
  for (int i = 1; i < 1500; ++i) {
    const auto o = s.tick(0.02 * i, 0.02);
    last = o.mode;
    last_gnc = guidance_source_name(o.mode);
    const double r = (s.tgt_dyn.state.p - s.own_dyn.state.p).norm();
    min_range = std::min(min_range, r);
    if (radar_midcourse(o.mode)) {
      saw_midcourse = true;
      EXPECT_STREQ(guidance_source_name(o.mode), "radar-pn");
    }
    if (o.mode == Mode::Terminal) {
      saw_handover = true;
      EXPECT_STREQ(guidance_source_name(o.mode), "seeker-los");
    }
    if (o.fire_ok) {
      fire_ok = true;
      EXPECT_EQ(o.mode, Mode::EngageWindow);
      EXPECT_STREQ(intercept_phase_name(o.mode, false), "kill");
      break;
    }
  }
  EXPECT_TRUE(saw_midcourse) << "last=" << mode_name(last) << " gnc=" << last_gnc
                             << " min_r=" << min_range;
  EXPECT_TRUE(saw_handover) << "last=" << mode_name(last) << " min_r=" << min_range;
  EXPECT_TRUE(fire_ok) << "last=" << mode_name(last) << " reason=" << s.last_reason
                       << " min_r=" << min_range;
  EXPECT_LT(min_range, 25.0);
  EXPECT_LE(s.own_dyn.state.v.norm(), kInterceptorVMaxMps + 2.0);
  EXPECT_GE(s.own_dyn.state.v.norm(), kInterceptorVMinMps - 15.0);
}

TEST(SilScenarios, FastHostileHandoverAndClutterReject) {
  Sil s;
  GeofenceConfig fc;
  fc.radius_h_m = 2000.0;
  fc.z_down_min = -200.0;
  s.fence = Geofence(fc);
  s.gcfg.v_min_mps = kInterceptorVMinMps;
  s.gcfg.v_max_mps = kInterceptorVMaxMps;
  s.mcfg.r_seeker_m = 500.0;
  s.mcfg.r_seeker_min_m = 1.0;
  s.mcfg.r_engage_m = 40.0;
  s.mm = ModeMachine(s.mcfg);
  MockEoIrConfig sc;
  sc.lock_range_m = 500.0;
  sc.min_range_m = 1.0;
  sc.gimbal_slaved = true;
  s.seeker = MockEoIrSeeker(sc);
  s.own_dyn.state.p = {0, 0, -20};
  s.own_dyn.state.v = {kInterceptorCruiseMps, 0, 0};
  s.tgt_dyn.state.p = {900.0, 0.0, -40.0};
  s.tgt_dyn.state.v = {-kmh_to_mps(200.0), 0.0, 0.0};
  s.seeker_enable = true;
  s.designate();
  s.tick(0.0, 0.02);
  s.armed = true;
  bool terminal = false;
  bool quality_ok = true;
  double t_term = 0.0;
  FusionOutput fused_term;
  for (int i = 1; i < 250; ++i) {
    const double t = 0.02 * i;
    const auto o = s.tick(t, 0.02);
    Ownship own;
    own.valid = true;
    own.state = s.own_dyn.state;
    const auto fused = s.fusion.update(t, own, o.mode);
    quality_ok = quality_ok && fused.quality_ok;
    if (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow) {
      terminal = true;
      t_term = t;
      fused_term = fused;
      EXPECT_TRUE(fused.quality_ok);
      EXPECT_LT(fused.nis_seeker, 13.82);
      break;
    }
  }
  EXPECT_TRUE(terminal);
  EXPECT_TRUE(quality_ok);

  // Clutter blob well off the live LOS must not steal the fused track.
  Ownship own;
  own.valid = true;
  own.state = s.own_dyn.state;
  const double y0 = fused_term.state.p.y();
  double az = 0.0;
  double el = 0.0;
  az_el_from_los(fused_term.state.p - own.state.p, az, el);
  SeekerMeasurement clutter{};
  clutter.t_s = t_term + 0.01;
  clutter.locked = true;
  clutter.associated = true;
  clutter.associated_track_id = 42;
  clutter.az_rad = az + 0.25;  // ~14° off cue
  clutter.el_rad = el;
  clutter.quality = 0.95;
  s.fusion.ingest_seeker(clutter);
  const auto fused = s.fusion.update(t_term + 0.02, own, Mode::Terminal);
  EXPECT_TRUE(fused.seeker_gated);
  EXPECT_GT(fused.nis_seeker, 9.21);
  EXPECT_NEAR(fused.state.p.y(), y0, 8.0);
}

TEST(SilScenarios, OperatorAbort) {
  Sil s;
  s.designate();
  s.tick(0.0, 0.02);
  s.armed = true;
  s.tick(0.02, 0.02);
  s.tick(0.04, 0.02);
  ModeMachine mm;
  ModeInput in;
  in.t_s = 0.1;
  in.has_valid_designation = true;
  in.arm_takeoff_granted = true;
  in.uplink_fresh = true;
  in.geofence_ok = true;
  in.intercept_in_fence = true;
  mm.step(in);
  in.arm_takeoff_granted = true;
  auto o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Midcourse);
  in.operator_abort = true;
  o = mm.step(in);
  EXPECT_EQ(o.mode, Mode::Abort);
}
