#include "cuas_core/mcu_inhibit.hpp"

#include <sstream>

namespace cuas {

McuInhibitOutput evaluate_mcu_inhibit(const McuInhibitInput& in, const McuInhibitConfig& cfg) {
  McuInhibitOutput out;
  out.reason_bits = 0;
  out.inhibit_people = in.inhibit_people || !in.site_clear;
  out.inhibit_ground = in.inhibit_ground;
  out.abort = in.abort;

  const bool have_sample = in.sample_valid && in.last_sample_t_s >= 0.0;
  const double age_s = have_sample ? (in.t_s - in.last_sample_t_s) : 1e9;
  out.stale = !have_sample || age_s >= cfg.watchdog_s || age_s < 0.0;

  if (!have_sample) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::PowerOn);
  }
  if (out.stale) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::Stale);
  }
  if (in.inhibit_people) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::People);
  }
  if (!in.site_clear) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::OccupancyUnknown);
  }
  if (in.inhibit_ground) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::Ground);
  }
  if (in.abort) {
    out.reason_bits |= static_cast<uint8_t>(McuInhibitReason::Abort);
  }

  out.enable = !out.stale && !out.inhibit_people && !out.inhibit_ground && !out.abort;
  if (out.enable) {
    out.reason_bits = static_cast<uint8_t>(McuInhibitReason::Ok);
  }
  return out;
}

PayloadAndOutput evaluate_payload_and(const PayloadAndInput& in) {
  PayloadAndOutput o;
  o.flight_gate = !in.abort;
  o.effector_gate =
      in.arm && !in.inhibit_people && !in.inhibit_ground && !in.inhibit_crowd;
  o.mcu_gate = in.mcu_enable;
  o.allow_arm = o.flight_gate && o.effector_gate && o.mcu_gate;
  o.allow_fire = in.fire && o.allow_arm;
  return o;
}

std::string mcu_reason_string(uint8_t reason_bits) {
  if (reason_bits == static_cast<uint8_t>(McuInhibitReason::Ok)) {
    return "ok";
  }
  std::ostringstream os;
  bool first = true;
  const auto add = [&](McuInhibitReason r, const char* name) {
    if (!mcu_reason_set(reason_bits, r)) {
      return;
    }
    if (!first) {
      os << ',';
    }
    first = false;
    os << name;
  };
  add(McuInhibitReason::PowerOn, "power_on");
  add(McuInhibitReason::Stale, "stale");
  add(McuInhibitReason::People, "people");
  add(McuInhibitReason::Ground, "ground");
  add(McuInhibitReason::Abort, "abort");
  add(McuInhibitReason::BadFrame, "bad_frame");
  add(McuInhibitReason::Disconnected, "disconnected");
  add(McuInhibitReason::OccupancyUnknown, "occupancy_unknown");
  const auto s = os.str();
  return s.empty() ? "unknown" : s;
}

}  // namespace cuas
