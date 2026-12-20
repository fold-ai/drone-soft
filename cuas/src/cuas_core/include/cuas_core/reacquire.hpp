#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

/// Yaw-toward predicted LOS when the target is off FOV. Not IBVS pixel PID.
struct ReacquireTurn {
  bool off_fov = false;
  double az_body_rad = 0.0;   // wrap(los_az − yaw); + = target right of nose
  double el_body_rad = 0.0;
  double yaw_cmd_rad = 0.0;   // NED yaw that puts LOS on boresight
  double yaw_rate_rps = 0.0;  // body-rate command, clamped
  double az_los_rad = 0.0;
  double el_los_rad = 0.0;
  bool valid = false;
};

/// Uplink NED LOS, overwritten by last seeker az/el when that measurement is associated.
inline ReacquireTurn compute_reacquire_turn(const Ownship& own, const PredLos& uplink,
                                            const SeekerMeasurement* last_seeker,
                                            const CameraModel& cam, double yaw_rate_gain = 2.0,
                                            double yaw_rate_max = 1.2) {
  ReacquireTurn t;
  if (!own.valid) {
    return t;
  }
  t.az_los_rad = uplink.az_rad;
  t.el_los_rad = uplink.el_rad;
  if (last_seeker && (last_seeker->associated || last_seeker->locked)) {
    t.az_los_rad = last_seeker->az_rad;
    t.el_los_rad = last_seeker->el_rad;
  } else if (!uplink.valid) {
    return t;
  }
  t.az_body_rad = wrap_pi(t.az_los_rad - own.yaw_rad);
  t.el_body_rad = t.el_los_rad;
  double u = 0, v = 0;
  t.off_fov = !cam.project(t.az_body_rad, t.el_body_rad, u, v);
  t.yaw_cmd_rad = t.az_los_rad;
  t.yaw_rate_rps = std::clamp(yaw_rate_gain * t.az_body_rad, -yaw_rate_max, yaw_rate_max);
  t.valid = true;
  return t;
}

}  // namespace cuas
