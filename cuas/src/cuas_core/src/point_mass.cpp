#include "cuas_core/point_mass.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

void PointMass3Dof::step(double dt, const Vec3& v_cmd, const Vec3& a_ff, double tau_v,
                         double v_max, double a_max, double yaw_cmd, double tau_yaw, double v_min) {
  const double tau = std::max(tau_v, 0.05);
  Vec3 a = (v_cmd - state.v) / tau + a_ff;
  const double an = a.norm();
  if (an > a_max && an > 1e-9) {
    a *= a_max / an;
  }
  state.v += a * dt;
  const double vn = state.v.norm();
  if (vn > v_max && vn > 1e-9) {
    state.v *= v_max / vn;
  } else if (v_min > 0.0 && vn > 1.0 && vn < v_min) {
    // Already moving (post-boost). Do not snap a stowed/rail-idle airframe to cruise.
    state.v *= v_min / vn;
  }
  state.p += state.v * dt;
  state.a = a;
  state.accel_valid = true;
  if (std::isfinite(yaw_cmd)) {
    double err = yaw_cmd - yaw;
    constexpr double kPi = 3.14159265358979323846;
    while (err > kPi) {
      err -= 2.0 * kPi;
    }
    while (err < -kPi) {
      err += 2.0 * kPi;
    }
    const double ty = std::max(tau_yaw, 0.05);
    yaw += err * (dt / ty);
  } else if (state.v.head<2>().norm() > 0.3) {
    yaw = std::atan2(state.v.y(), state.v.x());
  }
}

}  // namespace cuas
