#pragma once

#include "cuas_core/types.hpp"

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

}  // namespace cuas
