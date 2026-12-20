#pragma once

#include "cuas_core/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace cuas {

struct CameraModel {
  int width = 640;
  int height = 480;
  double fx = 1815.0;
  double fy = 1815.0;
  double cx = 320.0;
  double cy = 240.0;

  static CameraModel from_fov(int width, int height, double fov_az_rad, double fov_el_rad);

  /// Boresight along body-x (yaw). u right, v down. az/el relative to boresight.
  bool project(double az_cam, double el_cam, double& u, double& v) const;
  void unproject(double u, double v, double& az_cam, double& el_cam) const;

  double half_fov_az() const { return std::atan(cx / std::max(fx, 1e-6)); }
  double half_fov_el() const { return std::atan(cy / std::max(fy, 1e-6)); }
};

/// Pinhole apparent span (px) of a target of physical size `size_m` at `range_m`.
inline double apparent_span_px(const CameraModel& cam, double size_m, double range_m) {
  return cam.fx * size_m / std::max(range_m, 1e-9);
}

struct ImageDetection {
  double u = 0.0;
  double v = 0.0;
  double w = 0.0;
  double h = 0.0;
  double score = 0.0;
  uint8_t class_id = 1;  // Classification: 1=Uas, 0=Unknown, 2=Bird, 4=Person
  double class_score = 0.0;
  double p_uas = 0.0;
  double p_bird = 0.0;
  double p_person = 0.0;
};

struct PredLos {
  bool valid = false;
  uint64_t track_id = 0;
  double az_rad = 0.0;  // site NED
  double el_rad = 0.0;
  double range_m = 0.0;
  double closing_mps = 0.0;
  double yaw_rad = 0.0;  // ownship yaw for camera boresight
  double speed_mps = 0.0;  // |v| of designated target (uplink), not closing
};

PredLos predict_los(const Ownship& own, const KinematicState& tgt, uint64_t track_id);

double angular_separation(double az1, double el1, double az2, double el2);

}  // namespace cuas
