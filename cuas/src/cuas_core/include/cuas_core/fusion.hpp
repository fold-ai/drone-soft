#pragma once

#include "cuas_core/types.hpp"

#include <cstdint>

namespace cuas {

/// Hybrid centralized EKF: seeker sequential angle updates; uplink as IMF
/// (equivalent measurement). Do not copy ground IMM (CV/CA/CT) onto the air vehicle.
/// Range channel stays the uplink. Fusion drops mismatched associated_track_id.
/// Fail-closed if covariance, NIS, or speed envelope is inconsistent.
struct FusionConfig {
  double nis_azel_lock = 9.21;   // χ² 2-DOF 99%
  double nis_azel_hold = 13.82;  // 99.9%
  double nis_azel_break = 16.3;
  int nis_consec_fail = 3;
  double decorr_s = 0.15;         // IMF only on new packets; ~3 × 20 Hz
  double imf_mem_max_s = 0.40;    // CI if common memory older than this
  double q_acc = 12.0;            // DWNA, covers 100–800 km/h darts (~1.2 g)
  double sigma_azel_min_rad = 0.003;
  double sigma_att_rad = 0.0087;  // ~0.5° AHRS folded into R
  double quality_min = 0.40;
  double v_hostile_max_mps = kTargetVMaxMps;  // 800 km/h
  double v_hostile_margin = 1.15;
  double pos_sigma_max_m = 150.0;
  double pos_sigma_min_m = 0.02;
  double uplink_inflate_terminal = 9.0;  // P_u position scale in TERMINAL
  double seeker_stale_s = 0.25;
  double gate_angle_max_rad = 0.07;  // ~4° hard residual cap vs clutter
};

class FusionFilter {
 public:
  void reset();
  void set_config(const FusionConfig& cfg) { cfg_ = cfg; }
  const FusionConfig& config() const { return cfg_; }
  void set_designation(const Designation& d);
  bool ingest_uplink(TrackUpdate u, double t_receive_s);
  void ingest_seeker(const SeekerMeasurement& s);

  FusionOutput update(double t_now, const Ownship& own, Mode mode = Mode::Midcourse);

  bool uplink_fresh(double t_now, double stale_s) const;
  bool have_uplink() const { return have_uplink_; }
  const TrackUpdate& last_uplink() const { return last_uplink_; }
  uint64_t track_id() const { return track_id_; }
  const Mat6& covariance() const { return P_; }
  double last_nis_seeker() const { return last_nis_seeker_; }
  double last_nis_uplink() const { return last_nis_uplink_; }
  FusionMethod last_method() const { return last_method_; }
  bool seeker_gated() const { return seeker_gated_; }

  /// Naive Kalman with R = P_uplink (overcounts correlated packets). Test-only.
  static Mat6 naive_independent_fuse(const Mat6& P_local, const Mat6& P_uplink);

  /// IMF information increment after subtracting the last communicated uplink prior.
  static bool imf_equivalent(const Vec6& x_prev, const Mat6& P_prev, const Vec6& x_new,
                             const Mat6& P_new, Vec6* y_eq, Mat6* Y_eq);

  /// Covariance intersection (Julier/Uhlmann) when P12 is unknown.
  static bool covariance_intersection(const Vec6& xa, const Mat6& Pa, const Vec6& xb,
                                      const Mat6& Pb, Vec6* xc, Mat6* Pc);

  static double nis2(const Eigen::Matrix<double, 2, 1>& nu, const Eigen::Matrix2d& S);

 private:
  enum class UplinkApply { None, Imf, Ci, Reset };

  UplinkApply apply_uplink(const KinematicState& up, const Mat6& Pu, Mode mode);
  bool apply_seeker_angles(const SeekerMeasurement& s, const Ownship& own);
  void score(FusionOutput* out, const Ownship& own, Mode mode) const;

  FusionConfig cfg_{};
  uint64_t track_id_ = 0;
  bool have_uplink_ = false;
  bool have_state_ = false;
  TrackUpdate last_uplink_;
  uint32_t last_seq_ = 0;
  uint32_t last_imf_seq_ = 0;
  double last_uplink_receive_s_ = -1e9;
  SeekerMeasurement last_seeker_;
  bool have_seeker_ = false;
  KinematicState x_;
  Mat6 P_ = Mat6::Identity();
  double t_state_s_ = 0.0;

  bool have_imf_mem_ = false;
  Vec6 x_imf_prev_ = Vec6::Zero();
  Mat6 P_imf_prev_ = Mat6::Identity();
  double t_imf_mem_s_ = -1e9;

  double last_nis_seeker_ = 0.0;
  double last_nis_uplink_ = 0.0;
  int nis_fail_count_ = 0;
  FusionMethod last_method_ = FusionMethod::None;
  bool seeker_gated_ = false;
  bool seeker_updated_ = false;
  bool have_seeker_info_ = false;
};

}  // namespace cuas
