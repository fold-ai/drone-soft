#pragma once

#include "cuas_core/types.hpp"

#include <limits>

namespace cuas {

/// SIL point-mass interceptor (NED). Real PX4 inner loop replaces this on the airframe.
class PointMass3Dof {
 public:
  KinematicState state;
  double yaw = 0.0;

  void step(double dt, const Vec3& v_cmd, const Vec3& a_ff, double tau_v, double v_max,
            double a_max, double yaw_cmd = std::numeric_limits<double>::quiet_NaN(),
            double tau_yaw = 0.2, double v_min = 0.0);
};

}  // namespace cuas
