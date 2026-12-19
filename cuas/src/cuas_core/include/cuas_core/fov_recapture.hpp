#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_core/types.hpp"

namespace cuas {

/// Strapdown 90–120° keep-in-FOV / recapture. Not the vehicle law (PN/APN stays
/// TPN). When the designated UAS leaves the camera, body-point with PX4 accel + yaw.
enum class RecaptureSource : uint8_t { None = 0, SeekerCoast = 1, Uplink = 2, Blended = 3 };

struct RecaptureConfig {
  CameraModel cam = CameraModel::from_fov(640, 480, 1.745, 1.22);
  double fov_az_rad = 1.745;  // ~100° HFOV strapdown MVP
  double fov_el_rad = 1.22;   // ~70° VFOV
  double fov_margin = 1.0;    // 1 = hard FOV edge; <1 recaptures before the pixel border
  double t_seeker_coast_s = 0.40;
  double t_seeker_max_s = 2.0;
  double k_slew_mps2 = 12.0;
  double a_slew_max_mps2 = 12.0;
};

struct RecaptureInput {
  double t_now_s = 0.0;
  Ownship own;
  uint64_t designated_track_id = 0;
  const SeekerMeasurement* last_seeker = nullptr;  // last in-FOV associated measurement
  const TrackUpdate* uplink = nullptr;             // predict from t_valid, never "latest = now"
};

struct RecaptureCommand {
  bool needed = false;
  bool in_fov = true;
  bool prediction_valid = false;
  RecaptureSource source = RecaptureSource::None;
  Vec3 los_ned = Vec3::UnitX();
  double az_cam_rad = 0.0;
  double el_cam_rad = 0.0;
  double yaw_rad = 0.0;
  double yaw_error_rad = 0.0;
  double yaw_rate_rps = 0.0;
  double pitch_error_rad = 0.0;
  Vec3 accel_ned = Vec3::Zero();
};

/// Camera-frame az (right +) / el (up +) of a NED LOS through the strapdown camera.
void los_ned_to_cam(const Ownship& own, const Vec3& los_ned, double& az_cam, double& el_cam);

/// Predicted inertial LOS: last SeekerMeasurement coasted on los_rate, plus uplink
/// TrackUpdate cv_predict from t_valid. Recapture if the projection is off-frame.
RecaptureCommand compute_fov_recapture(const RecaptureInput& in, const RecaptureConfig& cfg);

/// Overlay: accel-only + yaw toward the predicted LOS. Does not mix PN (FOV barrier).
GuidanceCommand apply_fov_recapture(GuidanceCommand cmd, const RecaptureCommand& recap,
                                    const GuidanceConfig& gcfg);

bool latch_last_seeker(const SeekerMeasurement& s, uint64_t designated_track_id,
                       SeekerMeasurement* latched);

}  // namespace cuas
