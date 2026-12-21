#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace cuas {

KinematicState cv_predict(const KinematicState& s, double dt) {
  KinematicState o = s;
  if (dt <= 0.0) {
    return o;
  }
  if (s.accel_valid) {
    o.p = s.p + s.v * dt + 0.5 * s.a * dt * dt;
    o.v = s.v + s.a * dt;
  } else {
    o.p = s.p + s.v * dt;
  }
  return o;
}

void inflate_process_noise(Mat6& P, double dt, double q_acc) {
  const double dt2 = dt * dt;
  const double q = q_acc * q_acc;
  const double pos = q * dt2 * dt / 3.0;
  const double cross = q * dt2 / 2.0;
  const double vel = q * dt;
  for (int i = 0; i < 3; ++i) {
    P(i, i) += pos;
    P(i + 3, i + 3) += vel;
    P(i, i + 3) += cross;
    P(i + 3, i) += cross;
  }
}

Vec3 los_from_az_el(double az_rad, double el_rad) {
  const double c_el = std::cos(el_rad);
  return {c_el * std::cos(az_rad), c_el * std::sin(az_rad), -std::sin(el_rad)};
}

void az_el_from_los(const Vec3& r_ned, double& az_rad, double& el_rad) {
  az_rad = std::atan2(r_ned.y(), r_ned.x());
  el_rad = std::atan2(-r_ned.z(), std::hypot(r_ned.x(), r_ned.y()));
}

KinematicState seeker_to_ned(const SeekerMeasurement& s, const Ownship& own) {
  KinematicState out;
  const Vec3 los = los_from_az_el(s.az_rad, s.el_rad);
  out.p = own.state.p + los * s.range_m;

  // Spherical LOS-rate reconstruction of relative velocity.
  const double c_el = std::cos(s.el_rad);
  const double s_el = std::sin(s.el_rad);
  const double c_az = std::cos(s.az_rad);
  const double s_az = std::sin(s.az_rad);
  const Vec3 e_az(-s_az, c_az, 0.0);
  const Vec3 e_el(-s_el * c_az, -s_el * s_az, -c_el);
  const Vec3 v_rel = (s.range_m * s.los_rate_az * c_el) * e_az + (s.range_m * s.los_rate_el) * e_el;
  out.v = own.state.v + v_rel;
  out.accel_valid = false;
  return out;
}

double predicted_miss(const Vec3& r, const Vec3& v_rel, double t_go) {
  const double n = r.norm();
  if (n < 1e-6) {
    return 0.0;
  }
  const Vec3 e = r / n;
  const Vec3 zem = r + v_rel * t_go;
  return (zem - e * e.dot(zem)).norm();
}

double closing_speed(const Vec3& r, const Vec3& v_rel) {
  const double n = r.norm();
  if (n < 1e-6) {
    return 0.0;
  }
  return -r.dot(v_rel) / n;
}

double wrap_pi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double time_to_go(const Vec3& r, const Vec3& v_rel, double fallback_speed) {
  const double range = r.norm();
  const double vc = closing_speed(r, v_rel);
  if (vc > 0.5) {
    return range / vc;
  }
  const double spd = std::max(fallback_speed, 1.0);
  return range / spd;
}

namespace {

bool finite_vec(const Vec3& v) { return v.allFinite(); }

std::optional<double> earliest_t_go(double a, double b, double c, double t_max) {
  constexpr double kEps = 1e-9;
  auto accept = [t_max](double t) -> std::optional<double> {
    if (!std::isfinite(t) || t < -1e-6 || t > t_max) {
      return std::nullopt;
    }
    return std::max(0.0, t);
  };
  if (std::abs(a) < 1e-8) {
    if (std::abs(b) < kEps) {
      return std::abs(c) < kEps ? std::optional<double>(0.0) : std::nullopt;
    }
    return accept(-c / b);
  }
  const double disc = b * b - 4.0 * a * c;
  if (disc < 0.0) {
    return std::nullopt;
  }
  const double s = std::sqrt(disc);
  const double t1 = (-b - s) / (2.0 * a);
  const double t2 = (-b + s) / (2.0 * a);
  const auto a1 = accept(t1);
  const auto a2 = accept(t2);
  if (a1 && a2) {
    return std::min(*a1, *a2);
  }
  return a1 ? a1 : a2;
}

InterceptSolution solve_at_speed(const Vec3& interceptor_p, const Vec3& target_p,
                                 const Vec3& target_v, double v_i, double t_max) {
  InterceptSolution o;
  o.interceptor_speed_mps = v_i;
  o.target_speed_mps = target_v.norm();
  const Vec3 r = target_p - interceptor_p;
  const double a = target_v.squaredNorm() - v_i * v_i;
  const double b = 2.0 * r.dot(target_v);
  const double c = r.squaredNorm();
  const auto t = earliest_t_go(a, b, c, t_max);
  if (!t) {
    o.reason = "wrong heading";
    return o;
  }
  o.t_go_s = *t;
  o.intercept_ned = target_p + target_v * o.t_go_s;
  o.feasible = true;
  o.reason = "lead intercept";
  return o;
}

bool in_fence(const InterceptSolution& s, const InterceptBounds& b) {
  const Vec3 d = s.intercept_ned - b.fence_origin_ned;
  return std::hypot(d.x(), d.y()) <= b.fence_radius_m;
}

}  // namespace

InterceptSolution solve_lead_intercept(const Vec3& interceptor_p, const Vec3& target_p,
                                       const Vec3& target_v, const InterceptBounds& b) {
  InterceptSolution o;
  if (!finite_vec(interceptor_p) || !finite_vec(target_p) || !finite_vec(target_v)) {
    o.reason = "nonfinite kinematics";
    return o;
  }
  const double v_t = target_v.norm();
  o.target_speed_mps = v_t;
  if (v_t > b.target_v_max_mps + 1e-6) {
    o.reason = "too fast";
    return o;
  }

  const double v_max = std::max(1.0, b.interceptor_v_max_mps);
  const double v_min = std::clamp(b.interceptor_v_min_mps, 1.0, v_max);
  const double v_cruise = std::clamp(b.interceptor_cruise_mps, v_min, v_max);

  // Prefer cruise, then max/min, then a dense sample of the 400–600 km/h
  // envelope so crossing geometries that miss the three canonical speeds still
  // produce a collision-triangle PIP.
  constexpr int kExtra = 16;
  double speeds[3 + kExtra];
  speeds[0] = v_cruise;
  speeds[1] = v_max;
  speeds[2] = v_min;
  for (int i = 0; i < kExtra; ++i) {
    const double f = (static_cast<double>(i) + 0.5) / static_cast<double>(kExtra);
    speeds[3 + i] = v_min + f * (v_max - v_min);
  }

  InterceptSolution best_out;
  bool any = false;
  for (double v_i : speeds) {
    auto cand = solve_at_speed(interceptor_p, target_p, target_v, v_i, b.t_go_max_s);
    if (!cand.feasible) {
      continue;
    }
    any = true;
    if (in_fence(cand, b)) {
      return cand;
    }
    if (!best_out.feasible || cand.t_go_s < best_out.t_go_s) {
      best_out = cand;
    }
  }
  if (any) {
    best_out.feasible = false;
    best_out.reason = "outside geofence";
    return best_out;
  }
  const double range = (target_p - interceptor_p).norm();
  o.reason = (range / std::max(v_max, 1.0) > b.t_go_max_s) ? "too far" : "wrong heading";
  return o;
}

}  // namespace cuas
