#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_core/types.hpp"

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

namespace cuas {

/// Documented SIL T_cam_imu: FRD IMU → ROS optical (X right, Y down, Z forward).
inline Eigen::Matrix4d sil_T_cam_imu() {
  Eigen::Matrix4d T;
  T << 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.02, 1.0, 0.0, 0.0, -0.05, 0.0, 0.0, 0.0, 1.0;
  return T;
}

/// Kalibr camchain-imucam subset: T_cam_imu, timeshift, K.
/// SIL default is the documented FRD→optical frame, not Identity and not measured.
struct KalibrCamchain {
  std::string camera_model = "pinhole";
  std::string distortion_model = "radtan";
  /// fu, fv, pu, pv (Kalibr pinhole).
  std::array<double, 4> intrinsics{{268.6017, 343.3875, 320.0, 240.0}};
  std::vector<double> distortion_coeffs{0.0, 0.0, 0.0, 0.0};
  int width = 640;
  int height = 480;
  /// p_cam = T_cam_imu * p_imu (Kalibr). Homogeneous 4×4.
  Eigen::Matrix4d T_cam_imu = sil_T_cam_imu();
  /// t_imu = t_cam + timeshift_cam_imu (Kalibr wiki).
  double timeshift_cam_imu = 0.0;
  std::string rostopic = "/camera/image_raw";

  bool measured = false;
  std::string source = "sil_placeholder";
  std::string reason = "no camera on this host; cannot run kalibr_calibrate_imu_camera";
  double sigma_radar_rad = 0.008726646;
  double sigma_yaw_rad = 0.003490659;
  double sigma_extrinsics_rad = 0.005235988;
  double k_sigma = 3.0;
  bool loaded_from_file = false;

  Eigen::Matrix3d R_cam_imu() const { return T_cam_imu.block<3, 3>(0, 0); }
  Vec3 t_cam_imu() const { return T_cam_imu.block<3, 1>(0, 3); }
};

/// Strapdown looking along body +X: camera Z = IMU X, camera X = IMU Y, camera Y = IMU Z.
/// Lever arm: camera origin 5 cm forward, 2 cm up of IMU (CAD, not surveyed).
KalibrCamchain sil_placeholder_camchain();

/// Identity T_cam_imu (optical = FRD). Wrong for a forward-looking seeker — full-FOV miss.
KalibrCamchain identity_camchain();

/// Parse a Kalibr-shaped camchain YAML. Fails if cam0.T_cam_imu is missing.
bool load_kalibr_camchain(const std::string& path, KalibrCamchain* out, std::string* err = nullptr);

CameraModel camera_from_camchain(const KalibrCamchain& chain);

/// T_imu_body = I: EKF2 / SIL ownship is already FRD IMU.
Vec3 ned_to_imu(const Ownship& own, const Vec3& p_ned);
Vec3 imu_to_ned(const Ownship& own, const Vec3& p_imu);

Vec3 imu_to_cam(const KalibrCamchain& chain, const Vec3& p_imu);
Vec3 cam_to_imu(const KalibrCamchain& chain, const Vec3& p_cam);

/// Pinhole: p_cam.z must be > 0 (in front of the lens).
bool project_cam(const CameraModel& cam, const Vec3& p_cam, double& u, double& v);

/// Relative NED point (target − ownship) through T_cam_imu into pixels.
bool project_ned_to_image(const Ownship& own, const Vec3& p_rel_ned, const KalibrCamchain& chain,
                          const CameraModel& cam, double& u, double& v);

/// Pixel / angle 3σ RSS cue gate: radar + yaw/attitude + residual extrinsics.
struct CueGate {
  double sigma_radar_rad = 0.0;
  double sigma_yaw_rad = 0.0;
  double sigma_extrinsics_rad = 0.0;
  double sigma_rss_rad = 0.0;
  double k_sigma = 3.0;
  double gate_rad = 0.0;
  double sigma_px = 0.0;
  double gate_px = 0.0;
};

CueGate rss_cue_gate(const CameraModel& cam, const KalibrCamchain& chain);

bool in_rss_cue_gate(double u, double v, double u_cue, double v_cue, const CueGate& gate);

/// Project PredLos through T_cam_imu (yaw-only if quaternion is unused).
bool project_cue_to_image(const PredLos& cue, const KalibrCamchain& chain, const CameraModel& cam,
                          double& u, double& v);

/// Detection pixel → site NED az/el through T_cam_imu^T and ownship yaw/quat.
void unproject_to_ned(const CameraModel& cam, const KalibrCamchain& chain, const Ownship& own,
                      double u, double v, double& az_ned, double& el_ned);

}  // namespace cuas
