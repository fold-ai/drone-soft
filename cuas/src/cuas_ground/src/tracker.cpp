#include "cuas_ground/tracker.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/radar_ingest.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_ground {

cuas::Classification classify_kinematics(const cuas::KinematicState& s, float snr_db,
                                         cuas::Classification hint) {
  if (hint != cuas::Classification::Unknown) {
    return hint;
  }
  if (!cuas::is_finite(s)) {
    return cuas::Classification::Unknown;
  }
  const double alt_m = -s.p.z();
  const double spd_h = std::hypot(s.v.x(), s.v.y());
  const double spd = s.v.norm();
  // Person: on the plot, walking-class speed.
  if (alt_m < 2.5 && spd < 3.0) {
    return cuas::Classification::Person;
  }
  // Hovering Group 1/2 UAS.
  if (alt_m > 4.0 && spd < 1.8) {
    return cuas::Classification::Uas;
  }
  // Low-SNR darting return at bird-like airspeed, not a hover.
  if (snr_db > 0.f && snr_db < 10.f && spd_h > 4.0 && spd_h < 22.0 && alt_m > 3.0) {
    return cuas::Classification::Bird;
  }
  if (alt_m > 5.0 && spd > 2.0 && spd < 30.0) {
    return cuas::Classification::Uas;
  }
  return cuas::Classification::Unknown;
}

StationPlot station_from_radar(const RadarPlot& p) {
  StationPlot s;
  s.track_id = p.track_id;
  s.t_valid_s = p.t_valid_s;
  s.state.p = p.p_ned;
  s.state.v = p.v_ned;
  s.class_hint = p.classification;
  s.quality = p.quality;
  s.snr_db = p.snr_db;
  s.age_since_plot_s = static_cast<float>(std::max(0.0, p.t_receive_s - p.t_valid_s));
  s.plot_seq = p.plot_seq;
  s.sac = p.sac;
  s.sic = p.sic;
  const double sigma = p.sigma_m > 0.0 ? p.sigma_m : kUasSigmaDefaultM;
  const double s2 = sigma * sigma;
  s.covariance = cuas::Mat6::Identity();
  for (int i = 0; i < 3; ++i) {
    s.covariance(i, i) = s2;
    s.covariance(i + 3, i + 3) = std::max(0.25, s2);
  }
  return s;
}

RadarPlot radar_from_station(const StationPlot& s) {
  RadarPlot p;
  p.track_id = s.track_id;
  p.plot_seq = s.plot_seq;
  p.t_valid_s = s.t_valid_s;
  p.p_ned = s.state.p;
  p.cartesian_valid = true;
  p.v_ned = s.state.v;
  p.velocity_valid = cuas::is_finite(s.state.v);
  p.classification = s.class_hint;
  p.quality = s.quality;
  p.snr_db = s.snr_db;
  p.sac = s.sac;
  p.sic = s.sic;
  return p;
}

GroundTracker::GroundTracker(TrackerConfig cfg) : cfg_(cfg) {}

void GroundTracker::clear() {
  slots_.clear();
  next_id_ = 1000;
}

const FusedGroundTrack* GroundTracker::find(uint64_t id) const {
  const auto it = slots_.find(id);
  return it == slots_.end() ? nullptr : &it->second.tr;
}

std::vector<FusedGroundTrack> GroundTracker::tracks() const {
  std::vector<FusedGroundTrack> out;
  out.reserve(slots_.size());
  for (const auto& kv : slots_) {
    if (!kv.second.tr.tentative) {
      out.push_back(kv.second.tr);
    }
  }
  if (out.empty()) {
    for (const auto& kv : slots_) {
      out.push_back(kv.second.tr);
    }
  }
  return out;
}

uint64_t GroundTracker::associate(const RadarPlot& plot, double t_now) const {
  if (plot.track_id != 0 && slots_.count(plot.track_id) != 0) {
    return plot.track_id;
  }
  if (!plot.cartesian_valid) {
    return 0;
  }
  uint64_t best = 0;
  double best_d = cfg_.gate_chi2;
  for (const auto& kv : slots_) {
    if (in_batch_ && kv.second.updated_this_scan) {
      continue;  // greedy unique: one plot per track per scan
    }
    const auto& tr = kv.second.tr;
    const double dt = std::max(0.0, t_now - tr.t_valid_s);
    const cuas::KinematicState pred = cuas::cv_predict(tr.state, dt);
    const cuas::Vec3 d = plot.p_ned - pred.p;
    const double p00 = std::max(1.0, tr.covariance(0, 0));
    const double p11 = std::max(1.0, tr.covariance(1, 1));
    const double p22 = std::max(1.0, tr.covariance(2, 2));
    const double chi = d.x() * d.x() / p00 + d.y() * d.y() / p11 + d.z() * d.z() / p22;
    if (chi < best_d) {
      best_d = chi;
      best = kv.first;
    }
  }
  return best;
}

void GroundTracker::apply_update(Slot* s, const RadarPlot& plot, double t_receive_s) {
  const auto pred = s->imm.output();
  if (pred.valid && plot.cartesian_valid) {
    const cuas::Vec3 d = plot.p_ned - pred.state.p;
    const double p00 = std::max(1.0, pred.P(0, 0));
    const double p11 = std::max(1.0, pred.P(1, 1));
    const double p22 = std::max(1.0, pred.P(2, 2));
    const double chi = d.x() * d.x() / p00 + d.y() * d.y() / p11 + d.z() * d.z() / p22;
    if (chi > cfg_.gate_chi2 * 6.0) {
      return;  // clutter: do not yank the IMM with an ungated plot
    }
  }
  const double sigma = plot.sigma_m > 0.0 ? plot.sigma_m : cfg_.default_sigma_m;
  bool ok = false;
  if (plot.velocity_valid) {
    ok = s->imm.update_pv(plot.p_ned, plot.v_ned, sigma, std::max(0.5, sigma), plot.t_valid_s);
  } else {
    ok = s->imm.update_p(plot.p_ned, sigma, plot.t_valid_s);
  }
  if (!ok) {
    return;
  }
  const auto o = s->imm.output();
  s->tr.state = o.state;
  s->tr.covariance = o.P;
  s->tr.imm_mu = o.mu;
  s->tr.t_valid_s = plot.t_valid_s;
  s->tr.t_update_s = t_receive_s;
  s->tr.age_since_plot_s = static_cast<float>(std::max(0.0, t_receive_s - plot.t_valid_s));
  s->tr.plot_seq = plot.plot_seq;
  s->tr.snr_db = plot.snr_db;
  s->tr.quality = cuas::TrackQuality::Confirmed;
  s->tr.hits += 1;
  if (s->tr.hits >= cfg_.confirm_hits) {
    s->tr.tentative = false;
  }
  s->tr.classification = classify_kinematics(s->tr.state, s->tr.snr_db, plot.classification);
  s->updated_this_scan = true;
}

void GroundTracker::birth(const RadarPlot& plot, double t_receive_s) {
  Slot s;
  s.tr.track_id = plot.track_id != 0 ? plot.track_id : next_id_++;
  const double sigma = plot.sigma_m > 0.0 ? plot.sigma_m : cfg_.default_sigma_m;
  const cuas::Vec3 v = plot.velocity_valid ? plot.v_ned : cuas::Vec3::Zero();
  s.imm.init(plot.p_ned, v, plot.t_valid_s, sigma);
  const auto o = s.imm.output();
  s.tr.state = o.state;
  s.tr.covariance = o.P;
  s.tr.imm_mu = o.mu;
  s.tr.t_valid_s = plot.t_valid_s;
  s.tr.t_update_s = t_receive_s;
  s.tr.snr_db = plot.snr_db;
  s.tr.plot_seq = plot.plot_seq;
  s.tr.hits = 1;
  s.tr.tentative = cfg_.confirm_hits > 1;
  s.tr.quality = cuas::TrackQuality::Confirmed;
  s.tr.classification = classify_kinematics(s.tr.state, s.tr.snr_db, plot.classification);
  s.updated_this_scan = true;
  if (cfg_.confirm_hits <= 1) {
    s.tr.tentative = false;
  }
  slots_[s.tr.track_id] = std::move(s);
}

void GroundTracker::ingest_radar(const RadarPlot& plot_in, double t_receive_s) {
  RadarPlot plot = plot_in;
  if (!resolve_position(&plot) || !cuas::is_finite(plot.p_ned)) {
    return;
  }
  if (plot.velocity_valid && !cuas::is_finite(plot.v_ned)) {
    plot.velocity_valid = false;
  }
  plot.t_receive_s = t_receive_s;
  const double age = t_receive_s - plot.t_valid_s;
  if (std::isfinite(age) && age > cfg_.stale_horizon_s) {
    return;  // drop stale from the hot filter
  }
  auto apply_or_oosm = [&](Slot* s) {
    const double lag = s->tr.t_valid_s - plot.t_valid_s;
    const double t_keep = s->tr.t_valid_s;
    if (lag > 1e-6) {
      if (!cfg_.enable_oosm || lag > cfg_.oosm_horizon_s) {
        return;
      }
    }
    apply_update(s, plot, t_receive_s);
    if (lag > 1e-6 && s->imm.initialized()) {
      // Retrodict-update-predict: stay at the newest epoch, do not yank "now".
      s->imm.predict(t_keep);
      const auto o = s->imm.output();
      if (o.valid) {
        s->tr.state = o.state;
        s->tr.covariance = o.P;
        s->tr.imm_mu = o.mu;
        s->tr.t_valid_s = t_keep;
      }
    }
  };
  if (plot.track_id != 0) {
    auto it = slots_.find(plot.track_id);
    if (it != slots_.end()) {
      apply_or_oosm(&it->second);
      return;
    }
    birth(plot, t_receive_s);
    return;
  }
  const uint64_t id = associate(plot, t_receive_s);
  if (id != 0) {
    apply_or_oosm(&slots_[id]);
    return;
  }
  birth(plot, t_receive_s);
}

void GroundTracker::ingest_station(const StationPlot& plot, double t_now) {
  ingest_radar(radar_from_station(plot), t_now);
}

void GroundTracker::ingest_station_batch(const std::vector<StationPlot>& plots, double t_now) {
  for (auto& kv : slots_) {
    kv.second.updated_this_scan = false;
  }
  in_batch_ = true;
  for (const auto& p : plots) {
    ingest_station(p, t_now);
  }
  in_batch_ = false;
  tick(t_now);
}

void GroundTracker::tick(double t_now) {
  std::vector<uint64_t> dead;
  for (auto& kv : slots_) {
    auto& s = kv.second;
    const double age = t_now - s.tr.t_valid_s;
    s.tr.age_since_plot_s = static_cast<float>(std::max(0.0, age));
    if (!s.updated_this_scan && s.imm.initialized()) {
      s.imm.predict(t_now);
      const auto o = s.imm.output();
      s.tr.state = o.state;
      s.tr.covariance = o.P;
      s.tr.imm_mu = o.mu;
    }
    if (age > cfg_.drop_s) {
      dead.push_back(kv.first);
      continue;
    }
    if (age > cfg_.coast_s) {
      s.tr.quality = cuas::TrackQuality::Coasting;
    } else if (!s.updated_this_scan && age > 0.15) {
      s.tr.quality = cuas::TrackQuality::Coasting;
    }
    s.updated_this_scan = false;
  }
  for (uint64_t id : dead) {
    slots_.erase(id);
  }
}

}  // namespace cuas_ground
