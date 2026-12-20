#include "cuas_px4_adapter/offboard_map.hpp"

#include <cmath>
#include <limits>

namespace cuas_px4_adapter {
namespace {

constexpr double kPi = 3.14159265358979323846;
const float kNan = std::numeric_limits<float>::quiet_NaN();

float f32_or_nan(bool valid, double v) {
  if (!valid || !std::isfinite(v)) {
    return kNan;
  }
  return static_cast<float>(v);
}

double wrap_pi(double a) {
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

void enu_to_ned(const double in[3], double out[3]) {
  out[0] = in[1];   // north
  out[1] = in[0];   // east
  out[2] = -in[2];  // down
}

}  // namespace

MappedOffboard map_offboard_setpoint(const cuas_msgs::msg::OffboardSetpoint& in,
                                     uint64_t timestamp_us) {
  MappedOffboard out;
  out.mode.timestamp = timestamp_us;
  out.sp.timestamp = timestamp_us;
  out.sp.jerk = {kNan, kNan, kNan};

  if (in.frame == 1) {
    out.reason = "ecef rejected until a converter exists";
    return out;
  }
  if (in.frame != 0 && in.frame != 2) {
    out.reason = "unknown frame";
    return out;
  }

  double p[3] = {in.position[0], in.position[1], in.position[2]};
  double v[3] = {in.velocity[0], in.velocity[1], in.velocity[2]};
  double a[3] = {in.acceleration[0], in.acceleration[1], in.acceleration[2]};
  double yaw = in.yaw;
  double yawspeed = in.yawspeed;
  if (in.frame == 2) {
    double pn[3], vn[3], an[3];
    enu_to_ned(p, pn);
    enu_to_ned(v, vn);
    enu_to_ned(a, an);
    p[0] = pn[0];
    p[1] = pn[1];
    p[2] = pn[2];
    v[0] = vn[0];
    v[1] = vn[1];
    v[2] = vn[2];
    a[0] = an[0];
    a[1] = an[1];
    a[2] = an[2];
    if (std::isfinite(yaw)) {
      yaw = wrap_pi(kPi / 2.0 - yaw);
    }
    if (std::isfinite(yawspeed)) {
      yawspeed = -yawspeed;
    }
  }

  const bool pos = in.position_valid && std::isfinite(p[0]) && std::isfinite(p[1]) &&
                   std::isfinite(p[2]);
  const bool vel = in.velocity_valid && std::isfinite(v[0]) && std::isfinite(v[1]) &&
                   std::isfinite(v[2]);
  const bool acc = in.acceleration_valid && std::isfinite(a[0]) && std::isfinite(a[1]) &&
                   std::isfinite(a[2]);
  if (!pos && !vel && !acc) {
    out.reason = "no finite p/v/a";
    return out;
  }

  // First true OffboardControlMode flag wins. Unused TrajectorySetpoint fields
  // must be NaN so mc_pos_control does not keep running a higher loop.
  out.mode.position = pos;
  out.mode.velocity = !pos && vel;
  out.mode.acceleration = !pos && !vel && acc;
  out.mode.attitude = false;
  out.mode.body_rate = false;
  out.mode.thrust_and_torque = false;
  out.mode.direct_actuator = false;

  out.sp.position = {f32_or_nan(pos, p[0]), f32_or_nan(pos, p[1]), f32_or_nan(pos, p[2])};
  out.sp.velocity = {f32_or_nan(vel, v[0]), f32_or_nan(vel, v[1]), f32_or_nan(vel, v[2])};
  out.sp.acceleration = {f32_or_nan(acc, a[0]), f32_or_nan(acc, a[1]), f32_or_nan(acc, a[2])};
  out.sp.yaw = std::isfinite(yaw) ? static_cast<float>(yaw) : kNan;
  out.sp.yawspeed = std::isfinite(yawspeed) ? static_cast<float>(yawspeed) : kNan;
  out.ok = true;
  out.reason = pos ? "midcourse p+v+a FF" : (vel ? "velocity" : "terminal accel-only");
  return out;
}

}  // namespace cuas_px4_adapter
