#include "cuas_ground/station.hpp"

#include "cuas_core/kinematics.hpp"

namespace cuas_ground {

GroundStation::GroundStation(Config cfg) : cfg_(cfg), hitl_(cfg.deadman_timeout_s) {}

OperatorTrack* GroundStation::mutable_track(uint64_t id) {
  auto it = tracks_.find(id);
  return it == tracks_.end() ? nullptr : &it->second;
}

const OperatorTrack* GroundStation::track(uint64_t id) const {
  auto it = tracks_.find(id);
  return it == tracks_.end() ? nullptr : &it->second;
}

void GroundStation::ingest_plots(const std::vector<StationPlot>& plots, double /*t_now*/) {
  for (const auto& p : plots) {
    if (p.track_id == 0) {
      continue;
    }
    auto& t = tracks_[p.track_id];
    t.plot = p;
    if (!t.operator_class_set) {
      t.operator_class = p.class_hint;
    }
    if (t.designated && designation_) {
      designation_->last_state = p.state;
      designation_->covariance = p.covariance;
    }
  }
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

void GroundStation::set_inhibit_people(bool v) { hitl_.set_inhibit_people(v); }

void GroundStation::set_inhibit_ground(bool v) { hitl_.set_inhibit_ground(v); }

void GroundStation::set_inhibit_latch(bool v) { hitl_.set_inhibit_latch(v); }

void GroundStation::set_site_clear(bool v) { hitl_.set_site_clear(v); }

void GroundStation::set_deadman(bool held, double t_now) { hitl_.set_deadman(held, t_now); }

void GroundStation::tick(double t_now) { hitl_.tick(t_now); }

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
  cuas::TrackUpdate u;
  u.track_id = designation_->track_id;
  u.seq = ++uplink_seq_;
  const double latency = 0.04;
  u.t_valid_s = t_now - latency;
  u.t_sent_s = t_now - 0.01;
  u.frame = designation_->frame;
  u.state = cuas::cv_predict(t->plot.state, -latency);
  u.covariance = t->plot.covariance;
  u.quality = t->plot.quality;
  u.classification = designation_->classification;
  u.snr_db = t->plot.snr_db;
  u.age_since_plot_s = t->plot.age_since_plot_s;
  u.time_sync_quality = cfg_.time_sync_quality;
  u.engage_authorized = designation_->engage_authorized && !hitl_.state().abort_latched &&
                        !hitl_.state().inhibit_people && !hitl_.state().inhibit_latched;
  return u;
}

StationSnapshot GroundStation::snapshot() const {
  StationSnapshot s;
  s.designated = static_cast<bool>(designation_);
  if (designation_) {
    s.designated_track_id = designation_->track_id;
    s.designation_seq = designation_->designation_seq;
    s.engage_authorized = designation_->engage_authorized;
    s.operator_class = designation_->classification;
  }
  s.abort_latched = hitl_.state().abort_latched;
  s.inhibit_latched = hitl_.state().inhibit_latched;
  s.inhibit_people = hitl_.state().inhibit_people;
  s.inhibit_ground = hitl_.state().inhibit_ground;
  s.site_clear = hitl_.state().site_clear;
  s.deadman_ok = hitl_.state().deadman_ok;
  s.arm_requested = hitl_.state().arm_requested;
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
