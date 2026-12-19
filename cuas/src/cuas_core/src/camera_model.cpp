#include "cuas_core/camera_model.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

CameraModel CameraModel::from_fov(int width, int height, double fov_az_rad, double fov_el_rad) {
  CameraModel c;
  c.width = width;
  c.height = height;
  c.cx = 0.5 * static_cast<double>(width);
  c.cy = 0.5 * static_cast<double>(height);
  c.fx = c.cx / std::tan(0.5 * std::max(fov_az_rad, 1e-3));
  c.fy = c.cy / std::tan(0.5 * std::max(fov_el_rad, 1e-3));
  return c;
}

bool CameraModel::project(double az_cam, double el_cam, double& u, double& v) const {
  const double x = std::cos(el_cam) * std::sin(az_cam);
  const double y = -std::sin(el_cam);
  const double z = std::cos(el_cam) * std::cos(az_cam);
  if (z <= 1e-6) {
    return false;
  }
  u = fx * (x / z) + cx;
  v = fy * (y / z) + cy;
  return u >= 0.0 && v >= 0.0 && u < static_cast<double>(width) && v < static_cast<double>(height);
}

void CameraModel::unproject(double u, double v, double& az_cam, double& el_cam) const {
  const double x = (u - cx) / fx;
  const double y = (v - cy) / fy;
  az_cam = std::atan(x);
  el_cam = std::atan(-y);
}

PredLos predict_los(const Ownship& own, const KinematicState& tgt, uint64_t track_id) {
  PredLos p;
  if (!own.valid) {
    return p;
  }
  const Vec3 r = tgt.p - own.state.p;
  const Vec3 vr = tgt.v - own.state.v;
  p.range_m = r.norm();
  if (p.range_m < 1e-6) {
    return p;
  }
  az_el_from_los(r, p.az_rad, p.el_rad);
  p.closing_mps = closing_speed(r, vr);
  p.speed_mps = tgt.v.norm();
  p.track_id = track_id;
  p.yaw_rad = own.yaw_rad;
  p.valid = true;
  return p;
}

double angular_separation(double az1, double el1, double az2, double el2) {
  const Vec3 a = los_from_az_el(az1, el1);
  const Vec3 b = los_from_az_el(az2, el2);
  const double c = std::clamp(a.dot(b), -1.0, 1.0);
  return std::acos(c);
}

}  // namespace cuas
