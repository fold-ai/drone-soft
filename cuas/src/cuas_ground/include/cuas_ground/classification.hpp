#pragma once

// Operator-facing classification filter: drone vs bird vs person.
// Bird = no-fire, keep the radar track. Person = inhibit_people, never designate.

#include "cuas_core/types.hpp"

#include <cstdint>
#include <string>

namespace cuas_ground {

enum class OperatorVerdict : uint8_t {
  EngageOk = 0,       // drone / UAS — may designate with engage_authorized
  TrackNoFire = 1,    // bird or unknown — keep track, block TERMINAL / FIRE
  InhibitPeople = 2,  // person — fail-closed inhibit, do not designate
  Reject = 3          // friendly / invalid
};

inline OperatorVerdict operator_verdict(cuas::Classification c) {
  switch (c) {
    case cuas::Classification::Uas:
      return OperatorVerdict::EngageOk;
    case cuas::Classification::Bird:
    case cuas::Classification::Unknown:
      return OperatorVerdict::TrackNoFire;
    case cuas::Classification::Person:
      return OperatorVerdict::InhibitPeople;
    case cuas::Classification::Friendly:
      return OperatorVerdict::Reject;
  }
  return OperatorVerdict::Reject;
}

inline bool engage_class_ok(cuas::Classification c) { return c == cuas::Classification::Uas; }

/// Names the operator sees. ICD Uas is shown as "drone".
inline const char* operator_class_name(cuas::Classification c) {
  switch (c) {
    case cuas::Classification::Unknown:
      return "unknown";
    case cuas::Classification::Uas:
      return "drone";
    case cuas::Classification::Bird:
      return "bird";
    case cuas::Classification::Friendly:
      return "friendly";
    case cuas::Classification::Person:
      return "person";
  }
  return "invalid";
}

inline const char* verdict_reason(OperatorVerdict v) {
  switch (v) {
    case OperatorVerdict::EngageOk:
      return "drone: engage authorized if HITL latch set";
    case OperatorVerdict::TrackNoFire:
      return "no-fire: keep radar track (bird/unknown)";
    case OperatorVerdict::InhibitPeople:
      return "person: inhibit_people, do not designate";
    case OperatorVerdict::Reject:
      return "rejected class (friendly/invalid)";
  }
  return "rejected";
}

inline bool parse_operator_class(const std::string& name, cuas::Classification* out) {
  if (!out) {
    return false;
  }
  if (name == "drone" || name == "uas" || name == "UAS") {
    *out = cuas::Classification::Uas;
    return true;
  }
  if (name == "bird") {
    *out = cuas::Classification::Bird;
    return true;
  }
  if (name == "person" || name == "people") {
    *out = cuas::Classification::Person;
    return true;
  }
  if (name == "friendly") {
    *out = cuas::Classification::Friendly;
    return true;
  }
  if (name == "unknown") {
    *out = cuas::Classification::Unknown;
    return true;
  }
  return false;
}

}  // namespace cuas_ground
