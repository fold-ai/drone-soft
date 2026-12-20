#include "cuas_core/handoff.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {

std::optional<TrackUpdate> make_handoff_uplink(const HandoffSource& src, double t_publish,
                                               double t_sent, const HandoffConfig& cfg) {
  if (src.track_id == 0 || !is_finite(src.state)) {
    return std::nullopt;
  }
  if (src.time_sync_quality < cfg.min_time_sync_quality) {
    return std::nullopt;
  }
  if (cfg.drop_lost_quality && src.quality == TrackQuality::Lost) {
    return std::nullopt;
  }
  if (!std::isfinite(t_publish) || t_publish <= 0.0) {
    return std::nullopt;
  }

  double t_state = src.t_state_s;
  if (!(t_state > 0.0)) {
    t_state = src.t_plot_s;
  }
  if (!(t_state > 0.0)) {
    t_state = t_publish;
  }

  KinematicState s = src.state;
  Mat6 P = covariance_usable(src.covariance) ? src.covariance : Mat6::Identity();
  const double dt = t_publish - t_state;
  if (dt > cfg.max_extrapolate_s) {
    return std::nullopt;
  }
  if (dt > 1e-9) {
    s = cv_predict(s, dt);
    inflate_process_noise(P, dt);
  }
  if (!is_finite(s)) {
    return std::nullopt;
  }

  TrackUpdate u;
  u.track_id = src.track_id;
  u.seq = src.seq;
  // Publish epoch, never a guessed receive time. Air fills t_receive.
  u.t_valid_s = dt >= 0.0 ? t_publish : t_state;
  u.t_sent_s = t_sent > 0.0 ? t_sent : t_publish;
  u.t_receive_s = 0.0;
  u.uplink_latency_ns = 0;
  u.frame = src.frame;
  u.state = s;
  u.covariance = P;
  u.quality = src.quality;
  u.classification = src.classification;
  u.snr_db = src.snr_db;
  const double t_plot = src.t_plot_s > 0.0 ? src.t_plot_s : u.t_valid_s;
  u.age_since_plot_s = static_cast<float>(std::max(0.0, u.t_valid_s - t_plot));
  u.time_sync_quality = src.time_sync_quality;
  u.engage_authorized = src.engage_authorized;
  return u;
}

void stamp_handoff_rx(TrackUpdate* u, double t_receive_s) {
  if (!u) {
    return;
  }
  u->t_receive_s = t_receive_s;
  if (u->t_sent_s > 0.0 && t_receive_s >= u->t_sent_s) {
    u->uplink_latency_ns = static_cast<uint64_t>((t_receive_s - u->t_sent_s) * 1e9);
  } else {
    u->uplink_latency_ns = 0;
  }
}

HandoffDrop handoff_drop_reason(const TrackUpdate& u, double t_now, uint32_t last_seq, bool have_seq,
                                const HandoffConfig& cfg) {
  if (!is_finite(u.state) || !u.covariance.allFinite()) {
    return HandoffDrop::BadState;
  }
  if (u.time_sync_quality < cfg.min_time_sync_quality) {
    return HandoffDrop::BadSync;
  }
  if (cfg.drop_lost_quality && u.quality == TrackQuality::Lost) {
    return HandoffDrop::Lost;
  }
  if (have_seq && !seq_newer(last_seq, u.seq)) {
    return HandoffDrop::OldSeq;
  }
  if (u.t_valid_s > 0.0 && std::isfinite(t_now)) {
    const double age = t_now - u.t_valid_s;
    if (age > cfg.stale_s) {
      return HandoffDrop::Stale;
    }
  }
  return HandoffDrop::None;
}

std::optional<KinematicState> extrapolate_to_clock(const TrackUpdate& u, double t_now,
                                                   const HandoffConfig& cfg) {
  if (!is_finite(u.state)) {
    return std::nullopt;
  }
  const double dt = t_now - u.t_valid_s;
  if (dt > cfg.stale_s || dt > cfg.max_extrapolate_s) {
    return std::nullopt;
  }
  return cv_predict(u.state, std::max(dt, 0.0));
}

HandoffRx::HandoffRx(HandoffConfig cfg) : cfg_(cfg) {}

bool HandoffRx::ingest(TrackUpdate u, double t_receive_s) {
  if (track_id_ != 0 && u.track_id != track_id_) {
    last_drop_ = HandoffDrop::BadState;
    return false;
  }
  stamp_handoff_rx(&u, t_receive_s);
  last_drop_ = handoff_drop_reason(u, t_receive_s, last_seq_, have_, cfg_);
  if (last_drop_ != HandoffDrop::None) {
    return false;
  }
  last_ = u;
  last_seq_ = u.seq;
  have_ = true;
  last_receive_s_ = t_receive_s;
  if (track_id_ == 0) {
    track_id_ = u.track_id;
  }
  return true;
}

std::optional<KinematicState> HandoffRx::state_at(double t_now) const {
  if (!have_) {
    return std::nullopt;
  }
  return extrapolate_to_clock(last_, t_now, cfg_);
}

bool HandoffRx::link_fresh(double t_now, double uplink_stale_s) const {
  if (!have_) {
    return false;
  }
  if (last_.quality == TrackQuality::Lost) {
    return false;
  }
  return (t_now - last_receive_s_) <= uplink_stale_s;
}

double HandoffRx::state_age_s(double t_now) const {
  if (!have_) {
    return 1e9;
  }
  return std::max(0.0, t_now - last_.t_valid_s);
}

}  // namespace cuas
