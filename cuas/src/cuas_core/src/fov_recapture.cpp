#include "cuas_core/fov_recapture.hpp"

#include "cuas_core/kinematics.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace cuas {
namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_pi(double a) {
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

Vec3 saturate(const Vec3& v, double mag) {
  const double n = v.norm();
  if (n <= mag || n < 1e-9) {
    return v;
  }
  return v * (mag / n);
}

bool quat_usable(const Ownship& own) {
  const double n2 = own.qw * own.qw + own.qx * own.qx + own.qy * own.qy + own.qz * own.qz;
  if (n2 < 0.25) {
    return false;
  }
  const bool identity = std::abs(own.qw - 1.0) < 1e-6 && std::abs(own.qx) < 1e-6 &&
                        std::abs(own.qy) < 1e-6 && std::abs(own.qz) < 1e-6;
  return !identity;
}

Vec3 rotate_ned_to_body(const Ownship& own, const Vec3& v_ned) {
  if (quat_usable(own)) {
    Eigen::Quaterniond q(own.qw, own.qx, own.qy, own.qz);
    q.normalize();
    return q.conjugate() * v_ned;
  }
  const double c = std::cos(own.yaw_rad);
  const double s = std::sin(own.yaw_rad);
  return {c * v_ned.x() + s * v_ned.y(), -s * v_ned.x() + c * v_ned.y(), v_ned.z()};
}

Vec3 rotate_body_to_ned(const Ownship& own, const Vec3& v_body) {
  if (quat_usable(own)) {
    Eigen::Quaterniond q(own.qw, own.qx, own.qy, own.qz);
    q.normalize();
    return q * v_body;
  }
  const double c = std::cos(own.yaw_rad);
  const double s = std::sin(own.yaw_rad);
  return {c * v_body.x() - s * v_body.y(), s * v_body.x() + c * v_body.y(), v_body.z()};
}

Vec3 boresight_ned(const Ownship& own) {
  return rotate_body_to_ned(own, Vec3::UnitX());
}

bool seeker_usable(const SeekerMeasurement& s, uint64_t designated_track_id, double t_now,
                   double t_max) {
  if (designated_track_id != 0 && s.associated_track_id != designated_track_id) {
    return false;
  }
  if (s.ambiguous) {
    return false;
  }
  const double dt = t_now - s.t_s;
  return dt >= -0.05 && dt <= t_max;
}

bool uplink_usable(const TrackUpdate& u, uint64_t designated_track_id) {
  if (u.quality == TrackQuality::Lost) {
    return false;
  }
  if (designated_track_id != 0 && u.track_id != designated_track_id) {
    return false;
  }
  return is_finite(u.state);
}

}  // namespace

void los_ned_to_cam(const Ownship& own, const Vec3& los_ned, double& az_cam, double& el_cam) {
  const Vec3 b = rotate_ned_to_body(own, los_ned);
  az_cam = std::atan2(b.y(), b.x());
  el_cam = std::atan2(-b.z(), std::hypot(b.x(), b.y()));
}

bool latch_last_seeker(const SeekerMeasurement& s, uint64_t designated_track_id,
                       SeekerMeasurement* latched) {
  if (latched == nullptr) {
    return false;
  }
  if (designated_track_id == 0 || s.associated_track_id != designated_track_id) {
    return false;
  }
  if (s.ambiguous || !(s.locked || s.associated)) {
    return false;
  }
  *latched = s;
  return true;
}

RecaptureCommand compute_fov_recapture(const RecaptureInput& in, const RecaptureConfig& cfg) {
  RecaptureCommand out;
  if (!in.own.valid) {
    return out;
  }

  Vec3 los_sk = Vec3::Zero();
  Vec3 los_up = Vec3::Zero();
  bool sk_ok = false;
  bool up_ok = false;
  double dt_sk = 1e9;

  if (in.last_seeker != nullptr &&
      seeker_usable(*in.last_seeker, in.designated_track_id, in.t_now_s, cfg.t_seeker_max_s)) {
    dt_sk = in.t_now_s - in.last_seeker->t_s;
    const double az = in.last_seeker->az_rad + in.last_seeker->los_rate_az * std::max(dt_sk, 0.0);
    const double el = in.last_seeker->el_rad + in.last_seeker->los_rate_el * std::max(dt_sk, 0.0);
    los_sk = los_from_az_el(az, el);
    sk_ok = los_sk.norm() > 1e-9;
  }

  if (in.uplink != nullptr && uplink_usable(*in.uplink, in.designated_track_id)) {
    const double dt_up = in.t_now_s - in.uplink->t_valid_s;
    const KinematicState pred = cv_predict(in.uplink->state, dt_up);
    const Vec3 r = pred.p - in.own.state.p;
    if (r.norm() > 0.4) {
      los_up = r.normalized();
      up_ok = true;
    }
  }

  if (!sk_ok && !up_ok) {
    return out;
  }

  Vec3 los;
  if (sk_ok && up_ok) {
    const double w_s = 1.0 - std::clamp(dt_sk / std::max(cfg.t_seeker_coast_s, 1e-3), 0.0, 1.0);
    los = (w_s * los_sk + (1.0 - w_s) * los_up);
    const double n = los.norm();
    if (n < 1e-9) {
      los = los_up;
    } else {
      los /= n;
    }
    out.source = RecaptureSource::Blended;
  } else if (sk_ok) {
    los = los_sk.normalized();
    out.source = RecaptureSource::SeekerCoast;
  } else {
    los = los_up;
    out.source = RecaptureSource::Uplink;
  }

  out.los_ned = los;
  out.prediction_valid = true;
  los_ned_to_cam(in.own, los, out.az_cam_rad, out.el_cam_rad);

  double u = 0.0;
  double v = 0.0;
  const bool projected = cfg.cam.project(out.az_cam_rad, out.el_cam_rad, u, v);
  const double az_lim = 0.5 * cfg.fov_az_rad * std::clamp(cfg.fov_margin, 0.2, 1.0);
  const double el_lim = 0.5 * cfg.fov_el_rad * std::clamp(cfg.fov_margin, 0.2, 1.0);
  out.in_fov = projected && std::abs(out.az_cam_rad) <= az_lim && std::abs(out.el_cam_rad) <= el_lim;

  out.yaw_rad = std::atan2(los.y(), los.x());
  out.yaw_error_rad = wrap_pi(out.yaw_rad - in.own.yaw_rad);
  out.yaw_rate_rps = std::clamp(2.0 * out.yaw_error_rad, -1.2, 1.2);
  out.pitch_error_rad = out.el_cam_rad;
  out.needed = !out.in_fov;

  if (out.needed) {
    const Vec3 bore = boresight_ned(in.own);
    Vec3 a = cfg.k_slew_mps2 * (los - bore);
    out.accel_ned = saturate(a, cfg.a_slew_max_mps2);
  }
  return out;
}

GuidanceCommand apply_fov_recapture(GuidanceCommand cmd, const RecaptureCommand& recap,
                                    const GuidanceConfig& gcfg) {
  if (!recap.needed || !recap.prediction_valid) {
    return cmd;
  }
  cmd.valid = true;
  cmd.yaw_rad = recap.yaw_rad;
  cmd.accel_ned = saturate(recap.accel_ned, gcfg.a_max_mps2);
  cmd.position_valid = false;
  cmd.velocity_valid = false;
  cmd.acceleration_valid = true;
  return cmd;
}

}  // namespace cuas
