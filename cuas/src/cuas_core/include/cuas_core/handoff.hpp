#pragma once

// Radar → interceptor handoff over a delayed RF hop (Silvus 10 km class).
// Ground time-aligns the fused IMM state to the publish epoch. Air drops
// stale / unsynced / old-seq packets and extrapolates CV/CA from t_valid to
// the interceptor clock. Never treat the latest datagram as "now". Never
// predict on the ground to an estimated time-of-arrival.

#include "cuas_core/types.hpp"

#include <cstdint>
#include <optional>

namespace cuas {

struct HandoffConfig {
  /// Drop if interceptor t_now − t_valid exceeds this (state age, not link delay).
  double stale_s = 0.50;
  /// Do not CV-predict further than the coast budget.
  double max_extrapolate_s = 2.0;
  /// ICD: 0 = unusable (interceptor must coast). SIL default on TrackUpdate is 3.
  int min_time_sync_quality = 1;
  bool drop_lost_quality = true;
};

struct HandoffSource {
  uint64_t track_id = 0;
  uint32_t seq = 0;
  double t_plot_s = 0.0;   // last associated radar plot
  double t_state_s = 0.0;  // epoch of `state` (IMM after update or predict)
  KinematicState state;
  Mat6 covariance = Mat6::Identity();
  TrackQuality quality = TrackQuality::Confirmed;
  Classification classification = Classification::Uas;
  float snr_db = 0.f;
  Frame frame = Frame::Ned;
  int32_t time_sync_quality = 3;
  bool engage_authorized = true;
};

enum class HandoffDrop : uint8_t {
  None = 0,
  OldSeq,
  BadSync,
  Stale,
  Lost,
  BadState,
};

/// Unsigned wrap, same as packed RF latest-wins.
inline bool seq_newer(uint32_t last_seq, uint32_t seq) {
  return static_cast<int32_t>(seq - last_seq) > 0;
}

/// Predict the fused track to t_publish and stamp t_valid = t_publish.
/// t_sent is PHY TX. t_receive / uplink_latency stay 0 on the wire.
/// Caller must pass t_publish = send time, not a guessed TOA.
std::optional<TrackUpdate> make_handoff_uplink(const HandoffSource& src, double t_publish,
                                               double t_sent, const HandoffConfig& cfg = {});

void stamp_handoff_rx(TrackUpdate* u, double t_receive_s);

HandoffDrop handoff_drop_reason(const TrackUpdate& u, double t_now, uint32_t last_seq,
                                bool have_seq, const HandoffConfig& cfg = {});

/// CV/CA from t_valid → interceptor clock. Empty if stale or too old to predict.
std::optional<KinematicState> extrapolate_to_clock(const TrackUpdate& u, double t_now,
                                                   const HandoffConfig& cfg = {});

/// Air ingest: latest-wins, drop stale, extrapolate to interceptor t_now.
class HandoffRx {
 public:
  explicit HandoffRx(HandoffConfig cfg = {});

  void set_track_id(uint64_t id) { track_id_ = id; }
  const HandoffConfig& config() const { return cfg_; }

  bool ingest(TrackUpdate u, double t_receive_s);
  std::optional<KinematicState> state_at(double t_now) const;
  bool have() const { return have_; }
  /// Link freshness for COAST_UPLINK (receive clock, not t_valid).
  bool link_fresh(double t_now, double uplink_stale_s) const;
  double state_age_s(double t_now) const;
  const TrackUpdate& last() const { return last_; }
  HandoffDrop last_drop() const { return last_drop_; }

 private:
  HandoffConfig cfg_;
  uint64_t track_id_ = 0;
  bool have_ = false;
  TrackUpdate last_;
  uint32_t last_seq_ = 0;
  double last_receive_s_ = -1e9;
  HandoffDrop last_drop_ = HandoffDrop::None;
};

}  // namespace cuas
