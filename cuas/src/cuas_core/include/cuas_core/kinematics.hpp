#pragma once

#include "cuas_core/types.hpp"

#include <algorithm>

namespace cuas {

KinematicState cv_predict(const KinematicState& s, double dt);

void inflate_process_noise(Mat6& P, double dt, double q_acc = 2.0);

Vec3 los_from_az_el(double az_rad, double el_rad);

void az_el_from_los(const Vec3& r_ned, double& az_rad, double& el_rad);

KinematicState seeker_to_ned(const SeekerMeasurement& s, const Ownship& own);

/// Zero-effort miss perpendicular to LOS, for disable-envelope scoring (not kinetic impact).
double predicted_miss(const Vec3& r, const Vec3& v_rel, double t_go);

double closing_speed(const Vec3& r, const Vec3& v_rel);

double time_to_go(const Vec3& r, const Vec3& v_rel, double fallback_speed);

/// Wrap to (−π, π].
double wrap_pi(double a);

struct InterceptBounds {
  double interceptor_v_min_mps = kInterceptorVMinMps;
  double interceptor_v_max_mps = kInterceptorVMaxMps;
  double interceptor_cruise_mps = kInterceptorCruiseMps;
  double target_v_min_mps = kTargetVMinMps;
  double target_v_max_mps = kTargetVMaxMps;
  double t_go_max_s = kInterceptTGoMaxS;
  double fence_radius_m = 2000.0;
  Vec3 fence_origin_ned = Vec3::Zero();
};

struct InterceptSolution {
  bool feasible = false;
  Vec3 intercept_ned = Vec3::Zero();
  double t_go_s = 0.0;
  double interceptor_speed_mps = 0.0;
  double target_speed_mps = 0.0;
  const char* reason = "init";
};

inline InterceptBounds intercept_bounds_from(const GuidanceConfig& cfg) {
  InterceptBounds b;
  b.interceptor_v_max_mps = std::max(1.0, cfg.v_max_mps);
  b.interceptor_v_min_mps = std::clamp(cfg.v_min_mps, 1.0, b.interceptor_v_max_mps);
  b.interceptor_cruise_mps =
      std::clamp(kInterceptorCruiseMps, b.interceptor_v_min_mps, b.interceptor_v_max_mps);
  b.target_v_min_mps = cfg.target_v_min_mps;
  b.target_v_max_mps = cfg.target_v_max_mps;
  b.t_go_max_s = cfg.t_go_max_s;
  b.fence_radius_m = cfg.fence_radius_m;
  return b;
}

/// Collision-triangle lead intercept: the 3D point where the hostile will be
/// when the interceptor arrives there. Not fly-to-current-position. Fail-closed.
InterceptSolution solve_lead_intercept(const Vec3& interceptor_p, const Vec3& target_p,
                                       const Vec3& target_v, const InterceptBounds& b = {});

}  // namespace cuas
