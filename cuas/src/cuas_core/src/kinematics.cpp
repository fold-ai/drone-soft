#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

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

}  // namespace cuas
