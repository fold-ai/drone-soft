#include "cuas_core/handover_gates.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

bool pn_capture_ok(const Ownship& own, const FusionOutput& fused, const HandoverGates& g,
                   std::string* reason) {
  auto set = [&](bool ok, const char* r) {
    if (reason) {
      *reason = r;
    }
    return ok;
  };
  if (!own.valid || !fused.valid) {
    return set(false, "no ownship/fused state");
  }
  const Vec3 r = fused.state.p - own.state.p;
  const double range = r.norm();
  if (range < g.r_seeker_min_m) {
    return set(false, "inside min seeker range");
  }
  if (range > g.r_seeker_lock_m) {
    return set(false, "beyond seeker lock envelope; remain mid-course");
  }
  const Vec3 vr = fused.state.v - own.state.v;
  if (closing_speed(r, vr) < g.closing_mps_min) {
    return set(false, "closing speed below PN capture");
  }
  const double vn = own.state.v.norm();
  if (vn >= 2.0 && range > 1.0) {
    const double c = std::clamp(own.state.v.normalized().dot(r.normalized()), -1.0, 1.0);
    if (std::acos(c) > g.he_max_rad) {
      return set(false, "heading error above capture");
    }
  }
  return set(true, "PN capture");
}

double q_lock(double score, double nis, bool coasting, double size_ratio, bool id_ok,
              const HandoverGates& g) {
  const double q_score = std::clamp(score, 0.0, 1.0);
  const double q_nis = std::clamp(std::exp(-0.5 * nis / std::max(g.nis_q_gate, 1e-3)), 0.0, 1.0);
  const double q_coast = coasting ? 0.0 : 1.0;
  const double q_size = std::clamp(1.0 - std::abs(std::log(std::max(size_ratio, 1e-3))), 0.0, 1.0);
  const double q_id = id_ok ? 1.0 : 0.0;
  return g.q_w_score * q_score + g.q_w_nis * q_nis + g.q_w_coast * q_coast + g.q_w_size * q_size +
         g.q_w_id * q_id;
}

}  // namespace cuas
