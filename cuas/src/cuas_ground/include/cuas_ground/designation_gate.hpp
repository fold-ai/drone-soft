#pragma once

#include "cuas_core/arm_gate.hpp"
#include "cuas_core/types.hpp"
#include "cuas_ground/classification.hpp"

#include <string>

namespace cuas_ground {

struct DesignateRequest {
  uint64_t track_id = 0;
  cuas::Classification classification = cuas::Classification::Unknown;
  bool engage_authorized = false;
  cuas::KinematicState last_state;
  cuas::Mat6 covariance = cuas::Mat6::Identity();
  cuas::Frame frame = cuas::Frame::Ned;
  double t_now_s = 0.0;
  cuas::TrackQuality quality = cuas::TrackQuality::Confirmed;
  bool track_known = true;
};

struct DesignateDecision {
  bool accepted = false;
  std::string reason;
  cuas::Designation designation;
  bool raise_inhibit_people = false;
};

/// Designate-before-launch gate. Only a confirmed drone with engage_authorized
/// becomes the interceptor's TargetDesignation. Bird is not deleted. Person inhibits.
DesignateDecision evaluate_designate(const DesignateRequest& req);

/// Uplink TrackUpdate is only for a latched engage designation.
bool uplink_allowed(const cuas::Designation& d);

}  // namespace cuas_ground
