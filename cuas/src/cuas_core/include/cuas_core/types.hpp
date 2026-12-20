#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <string>

namespace cuas {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Vec6 = Eigen::Matrix<double, 6, 1>;

enum class Frame : uint8_t { Ned = 0, Ecef = 1, Enu = 2 };

enum class TrackQuality : uint8_t { Confirmed = 0, Coasting = 1, Lost = 2 };

enum class Classification : uint8_t {
  Unknown = 0,
  Uas = 1,
  Bird = 2,
  Friendly = 3,
  Person = 4
};

enum class Mode : uint8_t {
  Idle = 0,
  Designated = 1,
  Midcourse = 2,
  CoastUplink = 3,
  Terminal = 4,
  EngageWindow = 5,
  Abort = 6,
  Rtb = 7,
  CoastSeeker = 8,
  Reacquire = 9
};

enum class FusedSource : uint8_t { None = 0, Uplink = 1, Seeker = 2, Fused = 3 };

/// How the uplink prior was applied this cycle (seeker mix is `FusedSource`).
enum class FusionMethod : uint8_t { None = 0, Imf = 1, Ci = 2, Seeker = 3, Coast = 4 };

inline const char* mode_name(Mode m) {
  switch (m) {
    case Mode::Idle: return "IDLE";
    case Mode::Designated: return "DESIGNATED";
    case Mode::Midcourse: return "MIDCOURSE";
    case Mode::CoastUplink: return "COAST_UPLINK";
    case Mode::Terminal: return "TERMINAL";
    case Mode::EngageWindow: return "ENGAGE_WINDOW";
    case Mode::Abort: return "ABORT";
    case Mode::Rtb: return "RTB";
    case Mode::CoastSeeker: return "COAST_SEEKER";
    case Mode::Reacquire: return "REACQUIRE";
  }
  return "UNKNOWN";
}

inline bool radar_midcourse(Mode m) {
  return m == Mode::Midcourse || m == Mode::CoastUplink;
}

inline bool terminal_guidance(Mode m) {
  return m == Mode::Terminal || m == Mode::EngageWindow || m == Mode::CoastSeeker ||
         m == Mode::Reacquire;
}

/// COP intercept viz: radar midcourse → seeker handover → kill (latched until RESET).
inline const char* intercept_phase_name(Mode m, bool kill_latched) {
  if (kill_latched || m == Mode::EngageWindow) {
    return "kill";
  }
  if (terminal_guidance(m)) {
    return "handover";
  }
  if (radar_midcourse(m)) {
    return "midcourse";
  }
  return "idle";
}

inline const char* guidance_source_name(Mode m) {
  if (terminal_guidance(m)) {
    return "seeker-los";
  }
  if (radar_midcourse(m)) {
    return "radar-pn";
  }
  return "none";
}

struct KinematicState {
  Vec3 p = Vec3::Zero();
  Vec3 v = Vec3::Zero();
  Vec3 a = Vec3::Zero();
  bool accel_valid = false;
};

inline bool is_finite(const Vec3& v) { return v.allFinite(); }

inline bool is_finite(const KinematicState& s) {
  return is_finite(s.p) && is_finite(s.v) && (!s.accel_valid || is_finite(s.a));
}

inline bool covariance_usable(const Mat6& P) {
  if (!P.allFinite()) {
    return false;
  }
  for (int i = 0; i < 6; ++i) {
    if (P(i, i) <= 0.0) {
      return false;
    }
  }
  return true;
}

/// Envelope is specified in km/h; convert once. Loops use m/s only.
inline constexpr double kKmhToMps = 1000.0 / 3600.0;
inline constexpr double kmh_to_mps(double kmh) { return kmh * kKmhToMps; }
inline constexpr double kInterceptorVMinKmh = 400.0;
inline constexpr double kInterceptorVMaxKmh = 600.0;
inline constexpr double kInterceptorCruiseKmh = 500.0;
inline constexpr double kTargetVMinKmh = 100.0;
inline constexpr double kTargetVMaxKmh = 800.0;
inline constexpr double kInterceptorVMinMps = kmh_to_mps(kInterceptorVMinKmh);
inline constexpr double kInterceptorVMaxMps = kmh_to_mps(kInterceptorVMaxKmh);
inline constexpr double kInterceptorCruiseMps = kmh_to_mps(kInterceptorCruiseKmh);
inline constexpr double kTargetVMinMps = kmh_to_mps(kTargetVMinKmh);
inline constexpr double kTargetVMaxMps = kmh_to_mps(kTargetVMaxKmh);
inline constexpr double kInterceptTGoMaxS = 60.0;

struct Designation {
  uint64_t track_id = 0;
  double designated_at_s = 0.0;
  KinematicState last_state;
  Mat6 covariance = Mat6::Identity();
  Classification classification = Classification::Unknown;
  bool engage_authorized = false;
  uint32_t designation_seq = 0;
  Frame frame = Frame::Ned;
};

struct TrackUpdate {
  uint64_t track_id = 0;
  uint32_t seq = 0;
  double t_valid_s = 0.0;
  double t_sent_s = 0.0;
  double t_receive_s = 0.0;
  Frame frame = Frame::Ned;
  KinematicState state;
  Mat6 covariance = Mat6::Identity();
  TrackQuality quality = TrackQuality::Confirmed;
  Classification classification = Classification::Uas;
  float snr_db = 0.f;
  float age_since_plot_s = 0.f;
  uint64_t uplink_latency_ns = 0;
  int32_t time_sync_quality = 3;  // 3 = GNSS/PTP locked; 0 = unusable, interceptor coasts
  bool engage_authorized = false;
};

struct SeekerMeasurement {
  double t_s = 0.0;
  bool locked = false;
  bool associated = false;
  double range_m = 0.0;
  bool range_valid = false;  // true only if LRF/stereo/RF; monocular bbox is not range
  double range_to_go_s = 0.0;
  double az_rad = 0.0;
  double el_rad = 0.0;
  double los_rate_az = 0.0;
  double los_rate_el = 0.0;
  double quality = 0.0;
  uint64_t associated_track_id = 0;
  double bbox_u = 0.0;
  double bbox_v = 0.0;
  double bbox_w = 0.0;
  double bbox_h = 0.0;
  Classification classification = Classification::Unknown;
  double nis = 0.0;
  uint8_t confirm_hits = 0;
  bool ambiguous = false;
  bool in_fov = false;
  double yaw_err_rad = 0.0;  // body az of predicted LOS; + = target right of boresight
};

struct Ownship {
  double t_s = 0.0;
  KinematicState state;
  double yaw_rad = 0.0;
  double qw = 1.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  bool valid = false;
};

struct FusionOutput {
  bool valid = false;
  uint64_t track_id = 0;
  double t_s = 0.0;
  KinematicState state;
  Mat6 covariance = Mat6::Identity();
  FusedSource source = FusedSource::None;
  double t_go_s = 0.0;
  double predicted_miss_m = 0.0;
  double range_m = 0.0;
  Vec3 intercept_ned = Vec3::Zero();
  bool intercept_feasible = false;
  double quality = 0.0;
  double nis_seeker = 0.0;
  double nis_uplink = 0.0;
  FusionMethod method = FusionMethod::None;
  bool seeker_gated = false;
  bool quality_ok = false;
};

struct GuidanceCommand {
  Vec3 accel_ned = Vec3::Zero();
  Vec3 vel_ned = Vec3::Zero();
  Vec3 pos_ned = Vec3::Zero();
  Vec3 intercept_ned = Vec3::Zero();
  double yaw_rad = 0.0;
  double t_go_s = 0.0;
  double predicted_miss_m = 0.0;
  bool valid = false;
  bool position_valid = true;
  bool velocity_valid = true;
  bool acceleration_valid = true;
  double yaw_rate_rps = 0.0;  // body-rate analog for REACQUIRE / keep-in-FOV
  bool kinematic_feasible = true;
  const char* infeasible_reason = "";
};

struct GuidanceConfig {
  double nav_constant = 4.0;
  double a_max_mps2 = 25.0;
  double v_min_mps = kInterceptorVMinMps;
  double v_max_mps = kInterceptorVMaxMps;
  double target_v_min_mps = kTargetVMinMps;
  double target_v_max_mps = kTargetVMaxMps;
  double t_go_max_s = kInterceptTGoMaxS;
  double fence_radius_m = 2000.0;
  double dt_horizon_s = 0.2;
  double r_eff_m = 8.0;
  double r_engage_m = 25.0;
  double r_seeker_m = 60.0;
  double cruise_alt_down_m = -20.0;
  bool use_apn = true;
};

struct ModeConfig {
  double uplink_stale_s = 0.25;
  double t_coast_s = 1.5;
  double t_coast_seeker_hold_s = 0.40;
  double t_coast_seeker_fallback_s = 0.80;
  double t_acq_window_s = 2.0;
  double r_seeker_m = 400.0;
  double r_seeker_lock_m = 400.0;
  double r_seeker_min_m = 25.0;
  double r_seeker_max_m = 800.0;
  double r_engage_m = 25.0;
  double r_eff_m = 8.0;
  double min_seeker_quality = 0.55;
  double terminal_lost_s = 0.4;
  bool no_fire_if_coasting = true;
};

struct ModeInput {
  double t_s = 0.0;
  bool has_valid_designation = false;
  bool arm_takeoff_granted = false;
  bool uplink_fresh = false;
  bool seeker_lock = false;
  double seeker_range_m = 1e9;
  double seeker_quality = 0.0;
  bool geofence_ok = true;
  bool intercept_in_fence = true;
  bool intercept_feasible = true;
  bool inhibit_people = false;
  bool inhibit_ground = false;
  bool operator_abort = false;
  bool operator_inhibit = false;
  bool predicted_miss_inside_envelope = false;
  double range_m = 1e9;
  bool capture_ok = false;
  bool class_uas = true;
  bool class_bird = false;
  bool class_person = false;
  bool seeker_ambiguous = false;
  /// Tube/canister SIL: stay DESIGNATED (no offboard) until airborne.
  /// Seeker lock is also fail-closed until airborne when canister_required.
  bool canister_required = false;
  bool canister_airborne = true;
  /// Fail-closed: estimator covariance / NIS / speed envelope. Default true so
  /// unit tests that do not drive fusion still exercise the mode machine.
  bool fusion_ok = true;
};

struct ModeOutput {
  Mode mode = Mode::Idle;
  std::string reason;
  bool allow_offboard = false;
  bool arm_effector = false;
  bool fire_ok = false;
  bool abort_effector = false;
  bool rtb = false;
};

struct GeofenceConfig {
  Vec3 origin_ned = Vec3::Zero();
  double radius_h_m = 1500.0;
  double z_down_min = -150.0;
  double z_down_max = 2.0;
};

}  // namespace cuas
