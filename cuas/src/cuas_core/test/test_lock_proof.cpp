// SIL lock-proof suite. Proves intercept lock for visual-seeker-stack.md §2.4–2.6:
//  1. 1×1 m and 2–3 m UAS detections accepted
//  2. Bird-sized / bird-class rejected (no TERMINAL / no fire; radar track kept)
//  3. Target yaws/turns; lock holds ≥ kLockHoldMinS
//  4. Target exits FOV; interceptor yaws toward predicted LOS; lock reacquired
//  5. Uplink dropout → COAST_UPLINK → recover (not abort)

#include "cuas_core/arm_gate.hpp"
#include "cuas_core/camera_model.hpp"
#include "cuas_core/fusion.hpp"
#include "cuas_core/geofence.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/lock_acceptance.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/point_mass.hpp"
#include "cuas_core/reacquire.hpp"
#include "cuas_core/seeker_interface.hpp"
#include "cuas_core/vision_assoc.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

using namespace cuas;

namespace {

constexpr double kLockHoldMinS = 2.0;  // N seconds lock must hold through a turn
constexpr double kDt = 0.02;

CameraModel mvp_cam() {
  // Strapdown GS RGB 90–120° HFOV, imgsz=1280 (handover.yaml).
  return CameraModel::from_fov(1280, 960, 1.745, 1.22);
}

bool confirm_lock(double size_m, double range_m, Classification cls) {
  const auto cam = mvp_cam();
  HandoverGates g;
  LockAcceptance lock;
  const double span = apparent_span_px(cam, size_m, range_m);
  ImageDetection d;
  if (!cam.project(0.0, 0.0, d.u, d.v)) {
    d.u = cam.cx;
    d.v = cam.cy;
  }
  d.w = span;
  d.h = span;
  d.score = 0.95;
  d.class_id = static_cast<uint8_t>(cls);
  d.class_score = 0.95;

  PredLos cue;
  cue.valid = true;
  cue.track_id = 42;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.range_m = range_m;
  cue.closing_mps = 20.0;

  HandoverConfig hcfg = handover_from_gates(g);
  hcfg.sigma_px = 8.0;
  MnConfirm mn(g.seeker_confirm_m, g.seeker_confirm_n);
  bool locked = false;
  for (int i = 0; i < 8; ++i) {
    const auto a = associate_to_uplink({d}, cue, cam, hcfg);
    const bool box_ok = lock.acceptAutoBox(
        d.class_id, static_cast<float>(d.score), static_cast<float>(d.w), static_cast<float>(d.h),
        static_cast<uint16_t>(cam.width), static_cast<uint16_t>(cam.height),
        static_cast<float>(range_m), static_cast<float>(cam.fx));
    mn.push(a.ok && !a.ambiguous && box_ok);
    const bool env = vision_terminal_ok(a.ok, 0.9, range_m, hcfg);
    locked = env && mn.confirmed() && box_ok && cls == Classification::Uas &&
             span >= g.px_min_lock;
  }
  return locked;
}

struct Sil {
  ModeMachine mm;
  FusionFilter fusion;
  Geofence fence;
  MockEoIrSeeker seeker;
  PointMass3Dof own_dyn;
  PointMass3Dof tgt_dyn;
  GuidanceConfig gcfg;
  ModeConfig mcfg;
  HandoverGates gates;
  std::optional<Designation> des;
  bool armed = false;
  bool tracks = true;
  bool seeker_enable = false;
  Classification class_out = Classification::Uas;
  double tgt_yaw_rate = 0.0;
  double uplink_delay_s = 0.04;
  uint32_t seq = 0;
  Mode last = Mode::Idle;
  SeekerMeasurement last_sm{};
  GuidanceCommand last_cmd{};

  Sil() {
    mcfg = mode_config_from_gates(gates);
    mcfg.r_seeker_min_m = 1.0;
    mcfg.uplink_stale_s = 0.25;
    mm = ModeMachine(mcfg);
    own_dyn.state.p = {0, 0, -10};
    tgt_dyn.state.p = {50, 0, -18};
    tgt_dyn.state.v = {-8, 0, 0};
    GeofenceConfig fc;
    fc.radius_h_m = 400.0;
    fence = Geofence(fc);
    MockEoIrConfig sc;
    sc.lock_range_m = 80.0;
    sc.min_range_m = 1.0;
    sc.gimbal_slaved = true;
    seeker = MockEoIrSeeker(sc);
    gates.r_seeker_min_m = 1.0;
    gates.he_max_rad = 0.8;
  }

  void strapdown(double fov_az = 0.35) {
    MockEoIrConfig sc;
    sc.lock_range_m = 80.0;
    sc.min_range_m = 1.0;
    sc.gimbal_slaved = false;
    sc.fov_az_rad = fov_az;
    sc.fov_el_rad = fov_az * 0.75;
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
      sm.range_valid = false;
      sm.classification = class_out;
      fusion.ingest_seeker(sm);
    } else {
      fusion.ingest_seeker(SeekerMeasurement{});
    }
    last_sm = sm;

    const auto fused = fusion.update(t, own, last);
    ModeInput in;
    in.t_s = t;
    in.has_valid_designation = des && designation_valid(*des);
    in.arm_takeoff_granted = armed;
    in.uplink_fresh = fusion.uplink_fresh(t, mcfg.uplink_stale_s);
    in.seeker_lock = sm.locked && sm.associated;
    in.seeker_range_m = fused.range_m;
    in.seeker_quality = sm.quality;
    in.geofence_ok = fence.contains(own.state.p);
    in.intercept_in_fence = fused.valid ? fence.contains(fused.state.p) : true;
    in.predicted_miss_inside_envelope = fused.valid && fused.predicted_miss_m < gcfg.r_eff_m;
    in.range_m = fused.range_m;
    in.capture_ok = pn_capture_ok(own, fused, gates);
    in.fusion_ok = fused.valid && fused.quality_ok;
    in.class_bird = class_out == Classification::Bird;
    in.class_person = class_out == Classification::Person;
    in.class_uas = !in.class_bird && !in.class_person;
    auto mo = mm.step(in);
    last = mo.mode;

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
    last_cmd = cmd;
    if (cmd.valid) {
      own_dyn.step(dt, cmd.vel_ned, cmd.accel_ned, 0.4, gcfg.v_max_mps, gcfg.a_max_mps2,
                   cmd.yaw_rad);
    }
    if (std::abs(tgt_yaw_rate) > 1e-9) {
      const double c = std::cos(tgt_yaw_rate * dt);
      const double s = std::sin(tgt_yaw_rate * dt);
      const double vn = tgt_dyn.state.v.x();
      const double ve = tgt_dyn.state.v.y();
      tgt_dyn.state.v.x() = c * vn - s * ve;
      tgt_dyn.state.v.y() = s * vn + c * ve;
    }
    tgt_dyn.state = cv_predict(tgt_dyn.state, dt);
    return mo;
  }
};

void arm_into_flight(Sil& s) {
  s.designate();
  s.tick(0.0, kDt);
  s.armed = true;
}

}  // namespace

TEST(LockProofPixels, ApparentSpanMatchesPinhole) {
  const auto cam = mvp_cam();
  EXPECT_NEAR(apparent_span_px(cam, 1.0, 100.0), cam.fx / 100.0, 1e-9);
  EXPECT_GT(cam.fx, 400.0);
  EXPECT_LT(cam.fx, 700.0);  // ~100° HFOV at 1280
}

TEST(LockProofUasSize, OneMeterAndTwoToThreeMeterAccepted) {
  // Area gate 64 px² is tighter than side=6 for a square: span ≥ 8 px.
  // 1 m UAS on the MVP wide camera: R ≲ fx/8 ≈ 67 m.
  EXPECT_TRUE(confirm_lock(1.0, 60.0, Classification::Uas));
  EXPECT_TRUE(confirm_lock(2.5, 80.0, Classification::Uas));
  EXPECT_TRUE(confirm_lock(3.0, 80.0, Classification::Uas));
  EXPECT_TRUE(confirm_lock(2.5, 150.0, Classification::Uas));
}

TEST(LockProofUasSize, OneMeterTooFarFailsPixelGate) {
  // Honest wide-FOV result: 1 m at 250 m is ~2 px — below px_min_lock.
  EXPECT_FALSE(confirm_lock(1.0, 250.0, Classification::Uas));
}

TEST(LockProofBird, BirdSizedUasClassRejected) {
  EXPECT_FALSE(confirm_lock(0.25, 60.0, Classification::Uas));
  EXPECT_FALSE(confirm_lock(0.40, 80.0, Classification::Uas));
  // Enough pixels at 15 m, but implied span 0.25 m < uas_span_min_m (0.80).
  EXPECT_FALSE(confirm_lock(0.25, 15.0, Classification::Uas));
}

TEST(LockProofBird, BirdClassRejectedEvenIfLarge) {
  EXPECT_FALSE(confirm_lock(2.5, 60.0, Classification::Bird));
  LockAcceptance a;
  EXPECT_FALSE(a.classAllowedForLock(LockAcceptance::kBird));
  EXPECT_TRUE(a.classAllowedForLock(LockAcceptance::kUas));
}

TEST(LockProofBird, BirdBlocksTerminalKeepsRadarTrack) {
  Sil s;
  s.seeker_enable = true;
  s.class_out = Classification::Bird;
  arm_into_flight(s);
  bool terminal = false;
  bool mid = false;
  for (int i = 1; i < 200; ++i) {
    const auto o = s.tick(kDt * i, kDt);
    if (o.mode == Mode::Midcourse) {
      mid = true;
    }
    if (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow) {
      terminal = true;
      break;
    }
    EXPECT_FALSE(o.fire_ok);
  }
  EXPECT_TRUE(mid);
  EXPECT_FALSE(terminal);
  EXPECT_TRUE(s.tracks);  // bird = no-fire, not track-delete
}

TEST(LockProofHold, TargetTurnLockHoldsTwoSeconds) {
  Sil s;
  s.seeker_enable = true;
  s.tgt_dyn.state.p = {45, 2, -16};
  s.tgt_dyn.state.v = {-6, 4, 0};
  s.tgt_yaw_rate = 0.45;  // coordinated turn
  arm_into_flight(s);

  double hold = 0.0;
  double max_hold = 0.0;
  bool ever_lock = false;
  for (int i = 1; i < 400; ++i) {
    const auto o = s.tick(kDt * i, kDt);
    const bool locked = s.last_sm.locked && (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow);
    if (locked) {
      ever_lock = true;
      hold += kDt;
      max_hold = std::max(max_hold, hold);
    } else if (ever_lock) {
      hold = 0.0;
    }
  }
  EXPECT_TRUE(ever_lock);
  EXPECT_GE(max_hold, kLockHoldMinS);
}

TEST(LockProofFov, YawTowardPredictedLosThenReacquire) {
  Sil s;
  s.strapdown(0.35);  // ~20° mule FOV so a crossing exit is deterministic
  s.seeker_enable = true;
  s.own_dyn.state.p = {0, 0, -16};  // same altitude so el stays in FOV
  s.own_dyn.state.v = {10, 0, 0};
  s.own_dyn.yaw = 0.0;
  s.tgt_dyn.state.p = {40, 0, -16};
  s.tgt_dyn.state.v = {-4, 0, 0};
  arm_into_flight(s);

  bool saw_lock = false;
  int lock_i = 0;
  for (int i = 1; i < 150; ++i) {
    const auto o = s.tick(kDt * i, kDt);
    if (s.last_sm.locked && (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow)) {
      saw_lock = true;
      lock_i = i;
      break;
    }
  }
  ASSERT_TRUE(saw_lock);

  // Shove the target out of the strapdown FOV (east of boresight).
  s.tgt_dyn.state.p.y() = 22.0;
  s.tgt_dyn.state.v = {-3, 6, 0};

  {
    Ownship own;
    own.valid = true;
    own.state = s.own_dyn.state;
    own.yaw_rad = s.own_dyn.yaw;
    const PredLos los = predict_los(own, s.tgt_dyn.state, 42);
    const auto turn = compute_reacquire_turn(own, los, nullptr, CameraModel::from_fov(640, 480, 0.35, 0.26));
    ASSERT_TRUE(turn.valid);
    EXPECT_TRUE(turn.off_fov);
    EXPECT_NEAR(turn.yaw_cmd_rad, los.az_rad, 1e-6);
    EXPECT_GT(turn.az_body_rad, 0.15);
  }

  bool saw_lost = false;
  bool yawed_toward_los = false;
  bool reacquired = false;
  for (int i = lock_i + 1; i < lock_i + 250; ++i) {
    const double t = kDt * i;
    const auto o = s.tick(t, kDt);
    Ownship own;
    own.valid = true;
    own.state = s.own_dyn.state;
    own.yaw_rad = s.own_dyn.yaw;
    const PredLos los = predict_los(own, s.tgt_dyn.state, 42);
    if (!s.last_sm.locked) {
      saw_lost = true;
      EXPECT_TRUE(o.mode == Mode::CoastSeeker || o.mode == Mode::Reacquire ||
                  o.mode == Mode::Midcourse || o.mode == Mode::CoastUplink);
      EXPECT_FALSE(o.fire_ok);
      if (s.last_cmd.valid && los.valid && std::abs(wrap_pi(los.az_rad)) > 0.15) {
        const double err_yaw = std::abs(wrap_pi(los.az_rad - s.own_dyn.yaw));
        const double err_cmd = std::abs(wrap_pi(los.az_rad - s.last_cmd.yaw_rad));
        if (err_cmd + 1e-3 < err_yaw || s.last_cmd.yaw_rad * los.az_rad > 0.0) {
          yawed_toward_los = true;
        }
      }
    } else if (saw_lost && (o.mode == Mode::Terminal || o.mode == Mode::EngageWindow)) {
      reacquired = true;
      break;
    }
  }
  EXPECT_TRUE(saw_lost);
  EXPECT_TRUE(yawed_toward_los);
  EXPECT_TRUE(reacquired);
}

TEST(LockProofUplink, DropoutCoastThenRecover) {
  Sil s;
  s.mcfg.t_coast_s = 1.2;
  s.mm = ModeMachine(s.mcfg);
  s.seeker_enable = false;
  arm_into_flight(s);

  bool mid = false;
  for (int i = 1; i < 40; ++i) {
    if (s.tick(kDt * i, kDt).mode == Mode::Midcourse) {
      mid = true;
    }
  }
  ASSERT_TRUE(mid);

  s.tracks = false;
  bool coast = false;
  Mode last = Mode::Idle;
  for (int i = 40; i < 55; ++i) {  // 0.3 s drop << T_coast
    last = s.tick(kDt * i, kDt).mode;
    if (last == Mode::CoastUplink) {
      coast = true;
    }
    EXPECT_NE(last, Mode::Abort);
    EXPECT_NE(last, Mode::Rtb);
  }
  EXPECT_TRUE(coast);

  s.tracks = true;
  bool recovered = false;
  for (int i = 55; i < 90; ++i) {
    last = s.tick(kDt * i, kDt).mode;
    if (last == Mode::Midcourse) {
      recovered = true;
      break;
    }
    EXPECT_NE(last, Mode::Abort);
  }
  EXPECT_TRUE(recovered);
}

TEST(LockProofMn, ThreeOfFiveRequired) {
  MnConfirm c(3, 5);
  c.push(true);
  c.push(true);
  EXPECT_FALSE(c.confirmed());
  c.push(true);
  EXPECT_TRUE(c.confirmed());
}
