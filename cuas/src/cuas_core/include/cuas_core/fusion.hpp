#pragma once

#include "cuas_core/types.hpp"

#include <cstdint>

namespace cuas {

/// Hybrid centralized EKF: seeker sequential angle updates; uplink as IMF
/// (equivalent measurement). Do not copy ground IMM (CV/CA/CT) onto the air vehicle.
/// Range channel stays the uplink. Fusion drops mismatched associated_track_id.
class FusionFilter {
 public:
  void reset();
  void set_designation(const Designation& d);
  bool ingest_uplink(TrackUpdate u, double t_receive_s);
  void ingest_seeker(const SeekerMeasurement& s);

  FusionOutput update(double t_now, const Ownship& own);

  bool uplink_fresh(double t_now, double stale_s) const;
  bool have_uplink() const { return have_uplink_; }
  const TrackUpdate& last_uplink() const { return last_uplink_; }
  uint64_t track_id() const { return track_id_; }
  const Mat6& covariance() const { return P_; }

  /// Naive Kalman with R = P_uplink (overcounts correlated packets). Test-only.
  static Mat6 naive_independent_fuse(const Mat6& P_local, const Mat6& P_uplink);

  /// IMF information increment after subtracting the last communicated uplink prior.
  static bool imf_equivalent(const Vec6& x_prev, const Mat6& P_prev, const Vec6& x_new,
                             const Mat6& P_new, Vec6* y_eq, Mat6* Y_eq);

 private:
  void apply_uplink_imf(const KinematicState& up, const Mat6& Pu);
  void apply_seeker_angles(const SeekerMeasurement& s, const Ownship& own);

  uint64_t track_id_ = 0;
  bool have_uplink_ = false;
  bool have_state_ = false;
  TrackUpdate last_uplink_;
  uint32_t last_seq_ = 0;
  double last_uplink_receive_s_ = -1e9;
  SeekerMeasurement last_seeker_;
  bool have_seeker_ = false;
  KinematicState x_;
  Mat6 P_ = Mat6::Identity();
  double t_state_s_ = 0.0;

  bool have_imf_mem_ = false;
  Vec6 x_imf_prev_ = Vec6::Zero();
  Mat6 P_imf_prev_ = Mat6::Identity();
};

}  // namespace cuas
