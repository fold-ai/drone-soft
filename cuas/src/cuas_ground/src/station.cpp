#include "cuas_ground/station.hpp"

#include "cuas_core/handoff.hpp"

#include <algorithm>

namespace cuas_ground {

GroundStation::GroundStation(Config cfg) : cfg_(cfg), hitl_(cfg.deadman_timeout_s) {
  TrackerConfig tc;
  tc.confirm_hits = 1;  // COP Tracks list is live on the first scan
  tracker_ = GroundTracker(tc);
}

OperatorTrack* GroundStation::mutable_track(uint64_t id) {
  auto it = tracks_.find(id);
  return it == tracks_.end() ? nullptr : &it->second;
}

const OperatorTrack* GroundStation::track(uint64_t id) const {
  auto it = tracks_.find(id);
  return it == tracks_.end() ? nullptr : &it->second;
}

void GroundStation::ingest_plots(const std::vector<StationPlot>& plots, double t_now) {
  last_tick_s_ = t_now;
  tracker_.ingest_station_batch(plots, t_now);
  std::unordered_map<uint64_t, OperatorTrack> next;
  for (const auto& ft : tracker_.tracks()) {
    OperatorTrack t;
    const auto it = tracks_.find(ft.track_id);
    if (it != tracks_.end()) {
      t = it->second;
    }
    t.plot.track_id = ft.track_id;
    t.plot.t_valid_s = ft.t_valid_s;
    t.plot.state = ft.state;
    t.plot.covariance = ft.covariance;
    t.plot.class_hint = ft.classification;
    t.plot.quality = ft.quality;
    t.plot.snr_db = ft.snr_db;
    t.plot.age_since_plot_s = ft.age_since_plot_s;
    t.plot.plot_seq = ft.plot_seq;
    if (!t.operator_class_set) {
      t.operator_class = ft.classification;
    }
    if (t.designated && designation_) {
      designation_->last_state = ft.state;
      designation_->covariance = ft.covariance;
    }
    next[ft.track_id] = t;
  }
  // Keep a designated track through a short radar hole so abort/coast stays operator-visible.
  if (designation_) {
    const auto dit = tracks_.find(designation_->track_id);
    if (dit != tracks_.end() && next.find(designation_->track_id) == next.end()) {
      auto kept = dit->second;
      kept.plot.quality = cuas::TrackQuality::Coasting;
      kept.plot.age_since_plot_s =
          static_cast<float>(std::max(0.0, t_now - kept.plot.t_valid_s));
      next[designation_->track_id] = kept;
    }
  }
  tracks_.swap(next);
}

GroundStation::ClassDecision GroundStation::set_operator_class(uint64_t track_id,
                                                              cuas::Classification c) {
  ClassDecision out;
  auto* t = mutable_track(track_id);
  if (!t) {
    out.reason = "track not on the radar list";
    return out;
  }
  const auto v = operator_verdict(c);
  t->operator_class = c;
  t->operator_class_set = true;
  if (v == OperatorVerdict::InhibitPeople) {
    hitl_.set_inhibit_people(true);
    out.inhibit_people = true;
    out.accepted = true;
    out.reason = verdict_reason(v);
    if (t->designated) {
      abort("person class on designated track");
    }
    return out;
  }
  if (v == OperatorVerdict::TrackNoFire && t->designated) {
    abort("class flipped off drone");
    out.accepted = true;
    out.reason = "bird/unknown on designated track: abort, radar track kept";
    return out;
  }
  if (v == OperatorVerdict::Reject) {
    out.reason = verdict_reason(v);
    return out;
  }
  out.accepted = true;
  out.reason = verdict_reason(v);
  return out;
}

DesignateDecision GroundStation::designate_from_request(const DesignateRequest& req) {
  DesignateRequest r = req;
  const auto* t = track(req.track_id);
  r.track_known = t != nullptr;
  if (t) {
    if (r.last_state.p.isZero() && r.last_state.v.isZero()) {
      r.last_state = t->plot.state;
      r.covariance = t->plot.covariance;
    }
    if (req.quality == cuas::TrackQuality::Confirmed) {
      r.quality = t->plot.quality;
    }
  }
  auto d = evaluate_designate(r);
  if (d.raise_inhibit_people) {
    hitl_.set_inhibit_people(true);
  }
  if (!d.accepted) {
    return d;
  }
  ++designation_seq_;
  d.designation.designation_seq = designation_seq_;
  designation_ = d.designation;
  hitl_.mark_designated();
  for (auto& kv : tracks_) {
    kv.second.designated = kv.first == req.track_id;
    if (kv.second.designated) {
      kv.second.operator_class = req.classification;
      kv.second.operator_class_set = true;
    }
  }
  return d;
}

DesignateDecision GroundStation::designate(uint64_t track_id, cuas::Classification operator_class,
                                           bool engage_authorized, double t_now) {
  DesignateRequest r;
  r.track_id = track_id;
  r.classification = operator_class;
  r.engage_authorized = engage_authorized;
  r.t_now_s = t_now;
  return designate_from_request(r);
}

cuas::ArmDecision GroundStation::request_arm(uint64_t track_id) {
  if (hitl_.state().abort_latched) {
    return {false, "abort latched"};
  }
  if (hitl_.state().inhibit_people || hitl_.state().inhibit_latched) {
    return {false, "inhibit latched"};
  }
  if (!hitl_.state().site_clear) {
    return {false, "site not clear"};
  }
  const auto d = cuas::evaluate_arm(designation_, track_id);
  if (d.accepted) {
    hitl_.mark_arm_requested();
  }
  return d;
}

void GroundStation::abort(const char* note) { hitl_.abort(note); }

void GroundStation::rtb(const char* note) { hitl_.rtb(note); }

void GroundStation::note_fire() { hitl_.note_fire(); }

void GroundStation::reset_sil() {
  hitl_.reset();
  designation_.reset();
  designation_seq_ = 0;
  uplink_seq_ = 0;
  for (auto& kv : tracks_) {
    kv.second.designated = false;
  }
}

void GroundStation::set_inhibit_people(bool v) { hitl_.set_inhibit_people(v); }

void GroundStation::set_inhibit_ground(bool v) { hitl_.set_inhibit_ground(v); }

void GroundStation::set_inhibit_latch(bool v) { hitl_.set_inhibit_latch(v); }

void GroundStation::set_site_clear(bool v) { hitl_.set_site_clear(v); }

void GroundStation::set_deadman(bool held, double t_now) { hitl_.set_deadman(held, t_now); }

void GroundStation::tick(double t_now) {
  last_tick_s_ = t_now;
  tracker_.tick(t_now);
  hitl_.tick(t_now);
  for (auto& kv : tracks_) {
    const auto* ft = tracker_.find(kv.first);
    if (!ft) {
      kv.second.plot.quality = cuas::TrackQuality::Lost;
      kv.second.plot.age_since_plot_s =
          static_cast<float>(std::max(0.0, t_now - kv.second.plot.t_valid_s));
      continue;
    }
    kv.second.plot.state = ft->state;
    kv.second.plot.covariance = ft->covariance;
    kv.second.plot.quality = ft->quality;
    kv.second.plot.age_since_plot_s = ft->age_since_plot_s;
    kv.second.plot.class_hint = ft->classification;
    kv.second.plot.t_valid_s = ft->t_valid_s;
    if (!kv.second.operator_class_set) {
      kv.second.operator_class = ft->classification;
    }
    if (kv.second.designated && designation_) {
      designation_->last_state = ft->state;
      designation_->covariance = ft->covariance;
    }
  }
}

std::optional<cuas::TrackUpdate> GroundStation::make_uplink(double t_now) {
  if (hitl_.state().abort_latched) {
    return std::nullopt;
  }
  if (!designation_ || !uplink_allowed(*designation_)) {
    return std::nullopt;
  }
  const auto* t = track(designation_->track_id);
  if (!t) {
    return std::nullopt;
  }
  cuas::HandoffSource src;
  src.track_id = designation_->track_id;
  src.seq = ++uplink_seq_;
  src.t_plot_s = t->plot.t_valid_s;
  src.t_state_s = last_tick_s_ > 0.0 ? last_tick_s_ : t_now;
  src.state = t->plot.state;
  src.covariance = t->plot.covariance;
  src.quality = t->plot.quality;
  src.classification = designation_->classification;
  src.snr_db = t->plot.snr_db;
  src.frame = designation_->frame;
  src.time_sync_quality = cfg_.time_sync_quality;
  src.engage_authorized = designation_->engage_authorized && !hitl_.state().abort_latched &&
                          !hitl_.state().inhibit_people && !hitl_.state().inhibit_latched &&
                          t->plot.quality != cuas::TrackQuality::Lost;
  // Time-align to publish epoch. Do not predict to estimated TOA — air does that.
  return cuas::make_handoff_uplink(src, t_now, t_now);
}

StationSnapshot GroundStation::snapshot() const {
  StationSnapshot s;
  s.designated = static_cast<bool>(designation_);
  if (designation_) {
    s.designated_track_id = designation_->track_id;
    s.designation_seq = designation_->designation_seq;
    s.engage_authorized = designation_->engage_authorized;
    s.operator_class = designation_->classification;
    const auto* t = track(designation_->track_id);
    if (t) {
      s.operator_class = t->operator_class;
    }
  }
  s.abort_latched = hitl_.state().abort_latched;
  s.inhibit_latched = hitl_.state().inhibit_latched;
  s.inhibit_people = hitl_.state().inhibit_people;
  s.inhibit_ground = hitl_.state().inhibit_ground;
  s.site_clear = hitl_.state().site_clear;
  s.deadman_ok = hitl_.state().deadman_ok;
  s.arm_requested = hitl_.state().arm_requested;
  s.rtb_latched = hitl_.state().rtb_latched;
  s.kill_latched = hitl_.state().kill_latched;
  s.radar_source = radar_source_name_;
  s.radar_track_count = static_cast<uint8_t>(tracks_.size());
  s.abort_note = hitl_.state().abort_note;
  s.tracks.reserve(tracks_.size());
  for (const auto& kv : tracks_) {
    s.tracks.push_back(kv.second);
  }
  return s;
}

}  // namespace cuas_ground
