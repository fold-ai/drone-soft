#include "cuas_core/vision_assoc.hpp"

#include "cuas_core/kalibr_camchain.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cuas {

AssocResult associate_to_uplink(const std::vector<ImageDetection>& dets, const PredLos& cue,
                                const CameraModel& cam, const HandoverConfig& cfg) {
  AssocResult best;
  if (!cue.valid || dets.empty()) {
    return best;
  }
  double u_cue = cam.cx;
  double v_cue = cam.cy;
  if (!project_cue_to_image(cue, cfg.camchain, cam, u_cue, v_cue)) {
    // Off FOV: do not associate. Reacquire yaws toward predicted LOS instead.
    return best;
  }
  const CueGate gate = rss_cue_gate(cam, cfg.camchain);
  const double su = std::max(cfg.sigma_px, 1.0);
  const double su2 = su * su;
  const double sv2 = su2;

  Ownship own_yaw;
  own_yaw.valid = true;
  own_yaw.yaw_rad = cue.yaw_rad;

  AssocResult second;
  for (const auto& d : dets) {
    if (d.score < 0.15) {
      continue;
    }
    if (d.class_id == static_cast<uint8_t>(Classification::Person) ||
        d.class_id == static_cast<uint8_t>(Classification::Bird)) {
      continue;  // person inhibit; bird = no-fire / reject lock
    }
    double az_ned = 0.0;
    double el_ned = 0.0;
    unproject_to_ned(cam, cfg.camchain, own_yaw, d.u, d.v, az_ned, el_ned);
    const double res = angular_separation(az_ned, el_ned, cue.az_rad, cue.el_rad);
    const double du = d.u - u_cue;
    const double dv = d.v - v_cue;
    const double nis = (du * du) / su2 + (dv * dv) / sv2;
    const bool in_rss = in_rss_cue_gate(d.u, d.v, u_cue, v_cue, gate) || res <= gate.gate_rad;
    const bool in_chi = nis <= cfg.nis_gate;
    const bool in_ang = res <= cfg.los_gate_rad;
    if (!in_rss) {
      continue;
    }
    if (!in_chi && !in_ang) {
      continue;
    }
    ++best.in_gate;
    AssocResult cand;
    cand.ok = true;
    cand.det = d;
    cand.residual_rad = res;
    cand.nis = nis;
    cand.az_rad = az_ned;
    cand.el_rad = el_ned;
    cand.in_gate = best.in_gate;
    if (!best.ok || nis < best.nis) {
      second = best;
      best = cand;
    } else if (!second.ok || nis < second.nis) {
      second = cand;
    }
  }
  // Ambiguous if two-in-gate or second-best NIS within 1.5× of best.
  if (best.ok && second.ok &&
      (second.nis <= 1.5 * std::max(best.nis, 1e-9) ||
       (best.in_gate >= 2 && second.nis <= cfg.nis_gate && best.nis <= cfg.nis_gate))) {
    best.ok = false;
    best.ambiguous = true;
  }
  return best;
}

bool vision_terminal_ok(bool associated, double quality, double range_m, const HandoverConfig& cfg,
                        std::string* reason) {
  auto set = [&](bool ok, const char* r) {
    if (reason) {
      *reason = r;
    }
    return ok;
  };
  if (!associated) {
    return set(false, "not associated to designated uplink track");
  }
  if (quality < cfg.min_quality) {
    return set(false, "lock quality below gate");
  }
  if (range_m < cfg.min_range_m) {
    return set(false, "inside min range");
  }
  if (range_m > cfg.r_seeker_m) {
    return set(false, "beyond seeker envelope; remain mid-course on uplink");
  }
  return set(true, "associated lock inside seeker envelope");
}

}  // namespace cuas
