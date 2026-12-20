#include "cuas_core/seeker_interface.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

MockEoIrSeeker::MockEoIrSeeker(MockEoIrConfig cfg) : cfg_(cfg), rng_(cfg.seed) {}

SeekerMeasurement MockEoIrSeeker::sample(double t_s, const Ownship& own,
                                         const std::optional<KinematicState>& truth_target) {
  SeekerMeasurement m;
  m.t_s = t_s;
  if (!cfg_.tube_fov_clear) {
    return m;
  }
  if (!own.valid || !truth_target.has_value()) {
    return m;
  }
  const Vec3 r = truth_target->p - own.state.p;
  const double range = r.norm();
  if (range < cfg_.min_range_m || range > cfg_.lock_range_m) {
    return m;
  }

  double az = 0.0;
  double el = 0.0;
  az_el_from_los(r, az, el);
  const double az_off = az - own.yaw_rad;
  const bool in_fov = cfg_.gimbal_slaved || (std::abs(az_off) <= 0.5 * cfg_.fov_az_rad &&
                                             std::abs(el) <= 0.5 * cfg_.fov_el_rad);
  if (!in_fov) {
    return m;
  }

  std::normal_distribution<double> n_range(0.0, cfg_.range_noise_m);
  std::normal_distribution<double> n_ang(0.0, cfg_.angle_noise_rad);
  m.locked = true;
  m.range_m = std::max(0.2, range + n_range(rng_));
  m.az_rad = az + n_ang(rng_);
  m.el_rad = el + n_ang(rng_);

  const Vec3 v_rel = truth_target->v - own.state.v;
  const double c_el = std::cos(el);
  const double s_el = std::sin(el);
  const double c_az = std::cos(az);
  const double s_az = std::sin(az);
  const Vec3 e_az(-s_az, c_az, 0.0);
  const Vec3 e_el(-s_el * c_az, -s_el * s_az, -c_el);
  if (range * std::max(c_el, 0.05) > 1e-3) {
    m.los_rate_az = v_rel.dot(e_az) / (range * std::max(c_el, 0.05));
    m.los_rate_el = v_rel.dot(e_el) / range;
  }
  m.quality = std::clamp(1.0 - 0.3 * (range / cfg_.lock_range_m), 0.6, 1.0);
  return m;
}

}  // namespace cuas
