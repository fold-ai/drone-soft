#include "cuas_ground/designation_gate.hpp"

namespace cuas_ground {

DesignateDecision evaluate_designate(const DesignateRequest& req) {
  DesignateDecision out;
  out.designation.track_id = req.track_id;
  out.designation.designated_at_s = req.t_now_s;
  out.designation.last_state = req.last_state;
  out.designation.covariance = req.covariance;
  out.designation.classification = req.classification;
  out.designation.engage_authorized = req.engage_authorized;
  out.designation.frame = req.frame;

  if (req.track_id == 0) {
    out.reason = "track_id required";
    return out;
  }
  if (!req.track_known) {
    out.reason = "track not on the radar list";
    return out;
  }
  if (req.t_now_s <= 0.0) {
    out.reason = "designated_at required (GPS-epoch time)";
    return out;
  }
  if (req.frame == cuas::Frame::Ecef) {
    out.reason = "ECEF designation not wired; use site NED/ENU";
    return out;
  }
  if (!cuas::is_finite(req.last_state)) {
    out.reason = "last_state not finite";
    return out;
  }
  if (!cuas::covariance_usable(req.covariance)) {
    out.reason = "covariance unusable";
    return out;
  }
  if (req.quality == cuas::TrackQuality::Lost || req.quality == cuas::TrackQuality::Coasting) {
    out.reason = "do not designate a coasting/lost track";
    return out;
  }

  const auto verdict = operator_verdict(req.classification);
  if (verdict == OperatorVerdict::InhibitPeople) {
    out.raise_inhibit_people = true;
    out.reason = verdict_reason(verdict);
    return out;
  }
  if (verdict == OperatorVerdict::Reject) {
    out.reason = verdict_reason(verdict);
    return out;
  }
  if (verdict == OperatorVerdict::TrackNoFire) {
    out.reason = req.classification == cuas::Classification::Bird
                     ? "bird: no-fire, radar track kept, do not designate"
                     : "classify as drone before designate-to-launch";
    return out;
  }
  if (!req.engage_authorized) {
    out.reason = "engage_authorized required before launch (HITL)";
    return out;
  }
  if (!engage_class_ok(req.classification)) {
    out.reason = "only drone class may be designated for engage";
    return out;
  }

  out.accepted = true;
  out.reason = "designated";
  return out;
}

bool uplink_allowed(const cuas::Designation& d) {
  return cuas::designation_valid(d) && d.engage_authorized && engage_class_ok(d.classification);
}

}  // namespace cuas_ground
