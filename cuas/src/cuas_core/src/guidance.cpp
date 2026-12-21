#include "cuas_core/guidance.hpp"

#include "cuas_core/fov_recapture.hpp"
#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {
namespace {

Vec3 saturate(const Vec3& v, double mag) {
  const double n = v.norm();
  if (n <= mag || n < 1e-9) {
    return v;
  }
  return v * (mag / n);
}

bool terminal_like(Mode mode) {
  return mode == Mode::Terminal || mode == Mode::EngageWindow || mode == Mode::CoastSeeker ||
         mode == Mode::Reacquire;
}

GuidanceCommand finish(const Ownship& own, const Vec3& a_cmd, const Vec3& v_pref,
                       const Vec3& intercept, const GuidanceConfig& cfg, double t_go, double miss,
                       bool accel_only) {
  GuidanceCommand c;
  c.accel_ned = saturate(a_cmd, cfg.a_max_mps2);
  Vec3 v_cmd = v_pref + c.accel_ned * cfg.dt_horizon_s;
  v_cmd = saturate(v_cmd, cfg.v_max_mps);
  c.vel_ned = v_cmd;
  c.pos_ned = own.state.p + v_cmd * cfg.dt_horizon_s;
  c.intercept_ned = intercept;
  c.yaw_rad = std::atan2(v_cmd.y(), v_cmd.x());
  c.t_go_s = t_go;
  c.predicted_miss_m = miss;
  c.valid = true;
  c.position_valid = !accel_only;
  c.velocity_valid = !accel_only;
  c.acceleration_valid = true;
  return c;
}

void apply_reacquire_yaw(GuidanceCommand* c, const Ownship& own, const FusionOutput& tgt,
                         const SeekerMeasurement* seeker, const GuidanceConfig& cfg) {
  RecaptureInput in;
  in.t_now_s = own.t_s;
  in.own = own;
  in.designated_track_id = tgt.track_id;
  in.last_seeker = seeker;
  TrackUpdate up;
  if (tgt.valid) {
    up.track_id = tgt.track_id;
    up.t_valid_s = tgt.t_s;
    up.state = tgt.state;
    up.quality = TrackQuality::Confirmed;
    in.uplink = &up;
  }
  const auto recap = compute_fov_recapture(in, RecaptureConfig{});
  if (!recap.prediction_valid) {
    return;
  }
  c->yaw_rad = recap.yaw_rad;
  c->yaw_rate_rps = recap.yaw_rate_rps;
  if (recap.needed) {
    *c = apply_fov_recapture(*c, recap, cfg);
  }
}

}  // namespace

GuidanceCommand hover_at(const Ownship& own, const Vec3& p_des, const GuidanceConfig& cfg) {
  GuidanceCommand c;
  const Vec3 err = p_des - own.state.p;
  Vec3 v_cmd = err / std::max(cfg.dt_horizon_s * 2.0, 0.4);
  v_cmd = saturate(v_cmd, 8.0);
  c.vel_ned = v_cmd;
  c.pos_ned = p_des;
  c.accel_ned = saturate((v_cmd - own.state.v) / 0.5, cfg.a_max_mps2);
  c.yaw_rad = own.yaw_rad;
  c.valid = true;
  c.position_valid = true;
  c.velocity_valid = true;
  c.acceleration_valid = true;
  return c;
}

GuidanceCommand rtb_command(const Ownship& own, const Vec3& pad_ned, const GuidanceConfig& cfg) {
  Vec3 home = pad_ned;
  home.z() = cfg.cruise_alt_down_m;
  const double horiz = std::hypot(own.state.p.x() - pad_ned.x(), own.state.p.y() - pad_ned.y());
  if (horiz < 8.0) {
    home.z() = -2.0;
  }
  return hover_at(own, home, cfg);
}

GuidanceCommand compute_guidance(const Ownship& own, const FusionOutput& tgt,
                                 const GuidanceConfig& cfg, Mode mode,
                                 const SeekerMeasurement* seeker) {
  if (!own.valid || !tgt.valid) {
    return {};
  }

  Vec3 r = tgt.state.p - own.state.p;
  Vec3 v_rel = tgt.state.v - own.state.v;
  Vec3 a_tgt = tgt.state.accel_valid ? tgt.state.a : Vec3::Zero();
  const bool term = terminal_like(mode) && seeker && seeker->associated;

  if (term) {
    // Seeker-referenced TPN. Do not map pixel offset → bank/pitch (image_homing GUIDED).
    const Vec3 los = los_from_az_el(seeker->az_rad, seeker->el_rad);
    const double R = std::max(tgt.range_m, 1.0);  // fused uplink range, not monocular
    r = los * R;
    const double c_el = std::cos(seeker->el_rad);
    const Vec3 e_az(-std::sin(seeker->az_rad), std::cos(seeker->az_rad), 0.0);
    const Vec3 e_el(-std::sin(seeker->el_rad) * std::cos(seeker->az_rad),
                    -std::sin(seeker->el_rad) * std::sin(seeker->az_rad), -c_el);
    const Vec3 omega = seeker->los_rate_az * e_az + seeker->los_rate_el * e_el;
    v_rel = Vec3::Zero();  // reconstructed below via closing * los + omega × r
    const double vc = std::max(closing_speed(tgt.state.p - own.state.p, tgt.state.v - own.state.v),
                               0.0);
    v_rel = -vc * los + omega.cross(r);
  }

  const double range = r.norm();
  if (range < 0.4) {
    return hover_at(own, own.state.p, cfg);
  }

  const Vec3 e_hat = r / range;
  const auto lead = solve_lead_intercept(own.state.p, tgt.state.p, tgt.state.v,
                                         intercept_bounds_from(cfg));
  if (!lead.feasible && !term) {
    GuidanceCommand bad;
    bad.kinematic_feasible = false;
    bad.infeasible_reason = lead.reason;
    bad.t_go_s = lead.t_go_s;
    bad.intercept_ned = lead.intercept_ned;
    return bad;
  }
  // Terminal seeker-LOS: keep TPN/APN even if the collision triangle goes
  // infeasible at short range. Midcourse stays fail-closed above.
  const double t_go = lead.feasible
                          ? lead.t_go_s
                          : time_to_go(r, v_rel, std::max(own.state.v.norm(), kInterceptorCruiseMps));
  Vec3 p_int = lead.feasible ? lead.intercept_ned : (own.state.p + r);
  if (tgt.state.accel_valid) {
    p_int += 0.5 * tgt.state.a * t_go * t_go;
  }
  const double miss = predicted_miss(r, v_rel, std::min(t_go, 30.0));

  const Vec3 omega = r.cross(v_rel) / (range * range);
  const double vc = std::max(closing_speed(r, v_rel), 0.0);
  Vec3 a_pn = cfg.nav_constant * vc * omega.cross(e_hat);
  if (cfg.use_apn) {
    const Vec3 a_t_perp = a_tgt - e_hat * e_hat.dot(a_tgt);
    a_pn += 0.5 * cfg.nav_constant * a_t_perp;
  }

  const Vec3 to_int = p_int - own.state.p;
  const double v_cc_mag = lead.feasible ? lead.interceptor_speed_mps
                                        : std::clamp(own.state.v.norm(), cfg.v_min_mps, cfg.v_max_mps);
  Vec3 v_cc = to_int.norm() > 1e-6 ? to_int.normalized() * v_cc_mag
                                   : saturate(own.state.v, cfg.v_max_mps);
  const double vn = v_cc.norm();
  if (vn > 1.0 && vn < cfg.v_min_mps) {
    v_cc *= cfg.v_min_mps / vn;
  }
  auto cmd = finish(own, a_pn, v_cc, p_int, cfg, t_go, miss, term);
  cmd.kinematic_feasible = lead.feasible;
  cmd.infeasible_reason = lead.feasible ? "" : lead.reason;
  if (mode == Mode::Reacquire || mode == Mode::CoastSeeker) {
    apply_reacquire_yaw(&cmd, own, tgt, seeker, cfg);
  }
  return cmd;
}

}  // namespace cuas
