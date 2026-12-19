#include "cuas_core/arm_gate.hpp"

namespace cuas {

bool designation_valid(const Designation& d) {
  if (d.track_id == 0) {
    return false;
  }
  if (d.designated_at_s <= 0.0) {
    return false;
  }
  if (!d.engage_authorized) {
    return false;
  }
  if (d.frame == Frame::Ecef) {
    // SIL/v1 guidance is site-NED; ECEF designation is accepted for ICD but must be
    // converted before arm. Reject until a converter is wired.
    return false;
  }
  if (!is_finite(d.last_state)) {
    return false;
  }
  if (!covariance_usable(d.covariance)) {
    return false;
  }
  if (d.classification == Classification::Bird || d.classification == Classification::Friendly) {
    return false;
  }
  if (d.classification != Classification::Uas && d.classification != Classification::Unknown) {
    return false;
  }
  return true;
}

ArmDecision evaluate_arm(const std::optional<Designation>& designation, uint64_t requested_track_id) {
  if (!designation.has_value()) {
    return {false, "no target designation; arm/takeoff inhibited"};
  }
  if (!designation_valid(*designation)) {
    return {false, "designation invalid (id, time, covariance, class, or authorize bit)"};
  }
  if (requested_track_id != 0 && requested_track_id != designation->track_id) {
    return {false, "arm track_id does not match designated track"};
  }
  return {true, "designation valid"};
}

}  // namespace cuas
