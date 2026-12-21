#include "cuas_core/canister.hpp"
#include "cuas_core/fusion.hpp"
#include "cuas_core/geofence.hpp"
#include "cuas_core/guidance.hpp"
#include "cuas_core/handoff.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_core/mcu_inhibit.hpp"
#include "cuas_core/mode_machine.hpp"
#include "cuas_core/point_mass.hpp"
#include "cuas_core/seeker_interface.hpp"
#include "cuas_radio/packed_track.hpp"

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <optional>
#include <string>
#include <vector>

using namespace cuas;

namespace {

struct FlightSpec {
  const char* name = "nypd";
  double hostile_kmh = 200.0;
  double interceptor_kmh = kInterceptorCruiseKmh;
  double tgt_n_m = 1500.0;
  double tgt_e_m = 8.0;
  double tgt_d_m = -80.0;
  double own_d_m = -80.0;
  double uplink_delay_s = 0.04;
  bool expect_kill = true;
  bool auto_hitl_fire = true;
  bool inhibit_people = false;
  bool mcu_fresh = true;
  bool require_canister = true;
  bool packed_udp = true;
};

struct FlightResult {
  bool pass = false;
  const char* fail = "";
  bool saw_stowed = false;
  bool saw_airborne = false;
  bool saw_midcourse = false;
  bool saw_handover = false;
  bool saw_fire_ok = false;
  bool payload_fire = false;
  bool packed_ok = true;
  bool mcu_enable_at_fire = false;
  double min_range_m = 1e9;
  double last_own_speed_mps = 0.0;
  Mode last_mode = Mode::Idle;
  CanisterPhase last_canister = CanisterPhase::Stowed;
  std::string last_reason;
};

struct FlightSil {
  ModeMachine mm;
  FusionFilter fusion;
  CanisterMachine canister;
  MockEoIrSeeker seeker;
  PointMass3Dof own_dyn;
  PointMass3Dof tgt_dyn;
  Geofence fence;
  GuidanceConfig gcfg;
  ModeConfig mcfg;
  FlightSpec spec;
  std::optional<Designation> des;
  uint32_t seq = 0;
  Mode last = Mode::Idle;
  bool boosted = false;
  bool operator_fire = false;
  bool operator_abort = false;

  explicit FlightSil(FlightSpec s) : spec(std::move(s)) {
    mcfg.t_coast_s = 0.8;
    mcfg.uplink_stale_s = 0.35;
    mcfg.r_seeker_m = 400.0;
    mcfg.r_seeker_lock_m = 400.0;
    mcfg.r_seeker_min_m = 25.0;
    mcfg.r_engage_m = 25.0;
    mcfg.r_eff_m = 8.0;
    mcfg.min_seeker_quality = 0.5;
    mm = ModeMachine(mcfg);
    gcfg.v_min_mps = kInterceptorVMinMps;
    gcfg.v_max_mps = kInterceptorVMaxMps;
    gcfg.r_eff_m = 8.0;
    gcfg.r_engage_m = 25.0;
    gcfg.r_seeker_m = 400.0;
    gcfg.a_max_mps2 = 30.0;
    gcfg.fence_radius_m = 2000.0;
    GeofenceConfig fc;
    fc.radius_h_m = 2000.0;
    fc.z_down_min = -400.0;
    fence = Geofence(fc);
    CanisterConfig cc;
    cc.t_init_s = 0.08;
    cc.t_hatch_s = 0.08;
    cc.t_eject_s = 0.12;
    canister = CanisterMachine(cc);
    MockEoIrConfig sc;
    sc.lock_range_m = 400.0;
    sc.min_range_m = 0.5;
    sc.gimbal_slaved = true;
    sc.tube_fov_clear = false;
    sc.angle_noise_rad = 0.001;
    seeker = MockEoIrSeeker(sc);
    own_dyn.state.p = {0.0, 0.0, spec.own_d_m};
    own_dyn.state.v = Vec3::Zero();
    tgt_dyn.state.p = {spec.tgt_n_m, spec.tgt_e_m, spec.tgt_d_m};
    const double vt = kmh_to_mps(spec.hostile_kmh);
    const Vec3 to_pad = -tgt_dyn.state.p;
    const double horiz = std::hypot(to_pad.x(), to_pad.y());
    if (horiz > 1.0) {
      tgt_dyn.state.v = Vec3(to_pad.x() / horiz * vt, to_pad.y() / horiz * vt, 0.0);
    } else {
      tgt_dyn.state.v = {-vt, 0.0, 0.0};
    }
  }

  void designate() {
    Designation d;
    d.track_id = 42;
    d.designated_at_s = 0.05;
    d.last_state = tgt_dyn.state;
    d.covariance = 4.0 * Mat6::Identity();
    d.classification = Classification::Uas;
    d.engage_authorized = true;
    des = d;
    fusion.set_designation(d);
  }

  bool ingest_packed(double t) {
    if (!des) {
      return false;
    }
    HandoffSource src;
    src.track_id = 42;
    src.seq = ++seq;
    src.t_state_s = std::max(0.01, t - spec.uplink_delay_s);
    src.t_plot_s = src.t_state_s;
    src.state = cv_predict(tgt_dyn.state, -spec.uplink_delay_s);
    src.covariance = 4.0 * Mat6::Identity();
    src.time_sync_quality = 3;
    src.engage_authorized = true;
    const double t_pub = std::max(0.02, t - 0.01);
    const auto u = make_handoff_uplink(src, t_pub, t_pub);
    if (!u) {
      return false;
    }
    if (!spec.packed_udp) {
      return fusion.ingest_uplink(*u, t);
    }
    const auto p = cuas_radio::pack(*u);
    TrackUpdate rx;
    if (!cuas_radio::unpack(p, &rx)) {
      return false;
    }
    return fusion.ingest_uplink(rx, t);
  }

  FlightResult run(int max_ticks = 1600) {
    FlightResult r;
    designate();
    const double dt = 0.02;
    for (int i = 0; i < max_ticks; ++i) {
      const double t = 0.05 + dt * i;
      CanisterInput cin;
      cin.t_s = t;
      cin.designated = true;
      cin.deadman_ok = true;
      cin.arm_requested = true;
      cin.inhibit = spec.inhibit_people;
      cin.operator_abort = operator_abort;
      cin.gps_ok = true;
      cin.att_ok = true;
      const auto can = canister.step(cin);
      r.last_canister = can.phase;
      if (can.phase == CanisterPhase::Stowed || can.phase == CanisterPhase::Init) {
        r.saw_stowed = true;
      }
      if (can.airborne) {
        r.saw_airborne = true;
      }
      seeker.set_tube_fov_clear(can.airborne);

      if (can.airborne && !boosted) {
        auto ib = intercept_bounds_from(gcfg);
        ib.fence_radius_m = 2000.0;
        const auto lead =
            solve_lead_intercept(own_dyn.state.p, tgt_dyn.state.p, tgt_dyn.state.v, ib);
        Vec3 dir = lead.feasible ? (lead.intercept_ned - own_dyn.state.p) : Vec3(1.0, 0.0, 0.0);
        if (dir.norm() < 1e-6) {
          dir = Vec3(1.0, 0.0, 0.0);
        }
        own_dyn.state.v = dir.normalized() * kmh_to_mps(spec.interceptor_kmh);
        own_dyn.yaw = std::atan2(own_dyn.state.v.y(), own_dyn.state.v.x());
        boosted = true;
      }

      Ownship own;
      own.valid = true;
      own.t_s = t;
      own.state = own_dyn.state;
      own.yaw_rad = own_dyn.yaw;

      r.packed_ok = ingest_packed(t) && r.packed_ok;

      SeekerMeasurement sm = seeker.sample(t, own, tgt_dyn.state);
      apply_tube_fov_lock_gate(sm, can.airborne);
      if (sm.locked) {
        sm.associated = true;
        sm.associated_track_id = 42;
        sm.classification = Classification::Uas;
        sm.range_valid = false;
      }
      fusion.ingest_seeker(sm);
      const auto fused = fusion.update(t, own, last);

      auto ib = intercept_bounds_from(gcfg);
      ib.fence_radius_m = 2000.0;
      InterceptSolution lead;
      if (fused.valid) {
        lead = solve_lead_intercept(own.state.p, fused.state.p, fused.state.v, ib);
      } else if (fusion.have_uplink()) {
        const auto pred = cv_predict(fusion.last_uplink().state, t - fusion.last_uplink().t_valid_s);
        lead = solve_lead_intercept(own.state.p, pred.p, pred.v, ib);
      }

      ModeInput in;
      in.t_s = t;
      in.has_valid_designation = true;
      in.arm_takeoff_granted = true;
      in.uplink_fresh = fusion.uplink_fresh(t, mcfg.uplink_stale_s);
      in.seeker_lock = sm.locked;
      in.seeker_range_m = sm.locked ? fused.range_m : 1e9;
      in.seeker_quality = sm.quality;
      in.geofence_ok = fence.contains(own.state.p);
      in.intercept_feasible = lead.feasible;
      in.intercept_in_fence = lead.feasible || std::string(lead.reason) != "outside geofence";
      in.inhibit_people = spec.inhibit_people;
      in.inhibit_ground = false;
      in.operator_abort = operator_abort;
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
      in.canister_required = spec.require_canister;
      in.canister_airborne = can.airborne;
      const auto mo = mm.step(in);
      last = mo.mode;
      r.last_mode = mo.mode;
      r.last_reason = mo.reason;
      if (radar_midcourse(mo.mode)) {
        r.saw_midcourse = true;
      }
      if (mo.mode == Mode::Terminal) {
        r.saw_handover = true;
      }
      if (mo.fire_ok) {
        r.saw_fire_ok = true;
      }

      McuInhibitInput min;
      min.t_s = t;
      min.sample_valid = spec.mcu_fresh;
      min.last_sample_t_s = spec.mcu_fresh ? t : -1.0;
      min.inhibit_people = spec.inhibit_people;
      min.site_clear = spec.mcu_fresh && !spec.inhibit_people;
      const auto mcu = evaluate_mcu_inhibit(min);
      if (spec.auto_hitl_fire && mo.fire_ok) {
        operator_fire = true;
      }
      PayloadAndInput pin;
      pin.arm = mo.arm_effector;
      pin.fire = mo.fire_ok && operator_fire;
      pin.mcu_enable = mcu.enable;
      pin.inhibit_people = spec.inhibit_people;
      const auto payload = evaluate_payload_and(pin);
      if (payload.allow_fire) {
        r.payload_fire = true;
        r.mcu_enable_at_fire = mcu.enable;
      }

      GuidanceCommand cmd;
      if (mo.allow_offboard && fused.valid) {
        cmd = compute_guidance(own, fused, gcfg, mo.mode, sm.locked ? &sm : nullptr);
      }
      if (cmd.valid) {
        own_dyn.step(dt, cmd.vel_ned, cmd.accel_ned, 0.35, gcfg.v_max_mps, gcfg.a_max_mps2,
                     cmd.yaw_rad, 0.2, can.airborne ? gcfg.v_min_mps : 0.0);
      }
      tgt_dyn.state = cv_predict(tgt_dyn.state, dt);
      const double rng = (tgt_dyn.state.p - own_dyn.state.p).norm();
      r.min_range_m = std::min(r.min_range_m, rng);
      r.last_own_speed_mps = own_dyn.state.v.norm();

      if (r.payload_fire && spec.expect_kill) {
        break;
      }
      if (mo.mode == Mode::Abort || mo.mode == Mode::Rtb) {
        break;
      }
    }

    if (spec.expect_kill) {
      if (!r.saw_stowed && spec.require_canister) {
        r.fail = "never STOWED/INIT";
      } else if (!r.saw_airborne && spec.require_canister) {
        r.fail = "never AIRBORNE";
      } else if (!r.packed_ok) {
        r.fail = "packed UDP drop";
      } else if (!r.saw_midcourse) {
        r.fail = "no radar-pn midcourse";
      } else if (!r.saw_handover) {
        r.fail = "no seeker-los handover";
      } else if (!r.saw_fire_ok) {
        r.fail = "no fire_ok";
      } else if (!r.payload_fire) {
        r.fail = "no MCU+HITL payload fire";
      } else if (r.min_range_m >= 25.0) {
        r.fail = "miss > 25 m";
      } else {
        r.pass = true;
      }
    } else {
      if (r.payload_fire) {
        r.fail = "payload fired when fail-closed";
      } else {
        r.pass = true;
      }
    }
    return r;
  }
};

std::vector<FlightSpec> nypd_hundred() {
  std::vector<FlightSpec> out;
  out.reserve(100);
  const double hostile[] = {100, 150, 200, 250, 300, 400, 500, 600, 700, 800};
  const double interceptor[] = {400, 500, 550, 600};
  const double ranges[] = {1200, 1400, 1600, 1750};
  const double east[] = {0, 12, -18, 28, -36};
  for (int n = 0; n < 80; ++n) {
    FlightSpec s;
    s.hostile_kmh = hostile[n % 10];
    s.interceptor_kmh = interceptor[(n / 10) % 4];
    s.tgt_n_m = ranges[n % 4];
    s.tgt_e_m = east[n % 5];
    s.expect_kill = true;
    s.auto_hitl_fire = true;
    out.push_back(s);
  }
  for (int k = 0; k < 5; ++k) {
    FlightSpec s;
    s.hostile_kmh = 200.0;
    s.interceptor_kmh = 500.0;
    s.tgt_n_m = 1400.0;
    s.expect_kill = false;
    s.auto_hitl_fire = false;  // HITL still required
    out.push_back(s);
  }
  for (int k = 0; k < 5; ++k) {
    FlightSpec s;
    s.hostile_kmh = 200.0;
    s.interceptor_kmh = 500.0;
    s.tgt_n_m = 1400.0;
    s.expect_kill = false;
    s.inhibit_people = true;
    out.push_back(s);
  }
  for (int k = 0; k < 5; ++k) {
    FlightSpec s;
    s.hostile_kmh = 200.0;
    s.interceptor_kmh = 500.0;
    s.tgt_n_m = 1400.0;
    s.expect_kill = false;
    s.mcu_fresh = false;
    out.push_back(s);
  }
  for (int k = 0; k < 5; ++k) {
    FlightSpec s;
    s.hostile_kmh = 900.0;  // above 800 km/h envelope
    s.interceptor_kmh = 500.0;
    s.tgt_n_m = 1200.0;
    s.expect_kill = false;
    out.push_back(s);
  }
  return out;
}

}  // namespace

TEST(FlightSil, CanisterPackedUdpMcuSeekerKill) {
  FlightSpec s;
  s.hostile_kmh = 200.0;
  s.interceptor_kmh = 500.0;
  s.tgt_n_m = 1600.0;
  FlightSil sil(s);
  const auto r = sil.run();
  EXPECT_TRUE(r.pass) << r.fail << " last=" << mode_name(r.last_mode) << " reason=" << r.last_reason
                      << " min_r=" << r.min_range_m << " can=" << canister_phase_name(r.last_canister);
  EXPECT_TRUE(r.saw_stowed);
  EXPECT_TRUE(r.saw_airborne);
  EXPECT_TRUE(r.saw_midcourse);
  EXPECT_STREQ(guidance_source_name(Mode::Midcourse), "radar-pn");
  EXPECT_TRUE(r.saw_handover);
  EXPECT_STREQ(guidance_source_name(Mode::Terminal), "seeker-los");
  EXPECT_TRUE(r.saw_fire_ok);
  EXPECT_TRUE(r.payload_fire);
  EXPECT_TRUE(r.mcu_enable_at_fire);
  EXPECT_TRUE(r.packed_ok);
  EXPECT_LT(r.min_range_m, 25.0);
  EXPECT_LE(r.last_own_speed_mps, kInterceptorVMaxMps + 3.0);
  EXPECT_GE(r.last_own_speed_mps, kInterceptorVMinMps - 20.0);
}

TEST(FlightSil, HitlRequiredForPayloadFire) {
  FlightSpec s;
  s.hostile_kmh = 200.0;
  s.interceptor_kmh = 500.0;
  s.tgt_n_m = 1500.0;
  s.expect_kill = false;
  s.auto_hitl_fire = false;
  FlightSil sil(s);
  const auto r = sil.run();
  EXPECT_TRUE(r.pass) << r.fail;
  EXPECT_TRUE(r.saw_fire_ok) << "software fire_ok should open; HITL still required";
  EXPECT_FALSE(r.payload_fire);
}

TEST(FlightSil, McuPeopleInhibitBlocksFire) {
  FlightSpec s;
  s.hostile_kmh = 200.0;
  s.interceptor_kmh = 500.0;
  s.tgt_n_m = 1400.0;
  s.expect_kill = false;
  s.inhibit_people = true;
  FlightSil sil(s);
  const auto r = sil.run();
  EXPECT_TRUE(r.pass) << r.fail << " last=" << mode_name(r.last_mode);
  EXPECT_FALSE(r.payload_fire);
  EXPECT_FALSE(r.saw_airborne);  // canister inhibit blocks hatch
}

TEST(FlightSil, McuStaleBlocksFire) {
  FlightSpec s;
  s.hostile_kmh = 200.0;
  s.interceptor_kmh = 500.0;
  s.tgt_n_m = 1500.0;
  s.expect_kill = false;
  s.mcu_fresh = false;
  s.auto_hitl_fire = true;
  FlightSil sil(s);
  const auto r = sil.run();
  EXPECT_TRUE(r.pass) << r.fail;
  EXPECT_FALSE(r.payload_fire);
}

TEST(FlightSil, TooFastHostileFailClosed) {
  FlightSpec s;
  s.hostile_kmh = 900.0;
  s.interceptor_kmh = 500.0;
  s.tgt_n_m = 1200.0;
  s.expect_kill = false;
  FlightSil sil(s);
  const auto r = sil.run();
  EXPECT_TRUE(r.pass) << r.fail << " last=" << mode_name(r.last_mode);
  EXPECT_FALSE(r.payload_fire);
  EXPECT_FALSE(r.saw_fire_ok);
}

TEST(FlightSil, NypdEnvelopeHundredTrials) {
  const auto specs = nypd_hundred();
  ASSERT_EQ(specs.size(), 100u);
  int pass = 0;
  int fail = 0;
  int first_fail = -1;
  std::string first_why;
  for (int i = 0; i < 100; ++i) {
    FlightSil sil(specs[static_cast<size_t>(i)]);
    const auto r = sil.run();
    if (r.pass) {
      ++pass;
    } else {
      ++fail;
      if (first_fail < 0) {
        first_fail = i;
        first_why = std::string(r.fail) + " hostile=" + std::to_string(specs[static_cast<size_t>(i)].hostile_kmh) +
                    " int=" + std::to_string(specs[static_cast<size_t>(i)].interceptor_kmh) +
                    " last=" + mode_name(r.last_mode) + " reason=" + r.last_reason +
                    " min_r=" + std::to_string(r.min_range_m);
      }
    }
  }
  EXPECT_EQ(fail, 0) << "first_fail=" << first_fail << " " << first_why;
  EXPECT_EQ(pass, 100);
}
