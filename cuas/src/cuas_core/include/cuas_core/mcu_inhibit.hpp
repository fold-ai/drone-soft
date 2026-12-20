#pragma once

/// SIL model of an independent inhibit MCU. Not a live effector. NET/INERT only.
/// Power-on, stale, corrupt, and unknown occupancy are fail-closed (ENABLE low).

#include <cstdint>
#include <string>

namespace cuas {

enum class McuInhibitReason : uint8_t {
  Ok = 0,
  PowerOn = 1 << 0,
  Stale = 1 << 1,
  People = 1 << 2,
  Ground = 1 << 3,
  Abort = 1 << 4,
  BadFrame = 1 << 5,
  Disconnected = 1 << 6,
  OccupancyUnknown = 1 << 7,
};

struct McuInhibitConfig {
  double watchdog_s = 0.10;  // no sense sample inside this window → ENABLE low
};

/// Sense sample as seen by the independent board (people / ground / abort).
/// Defaults are the unsafe-unknown polarity: occupancy not proven, no sample yet.
struct McuInhibitInput {
  double t_s = 0.0;
  bool sample_valid = false;
  double last_sample_t_s = -1.0;
  bool inhibit_people = false;
  bool inhibit_ground = false;
  bool abort = false;
  bool site_clear = false;  // empty land is not a sensor reading
};

struct McuInhibitOutput {
  bool enable = false;  // payload ENABLE discrete; default open-circuit
  uint8_t reason_bits = static_cast<uint8_t>(McuInhibitReason::PowerOn);
  bool stale = true;
  bool inhibit_people = true;
  bool inhibit_ground = true;
  bool abort = true;
};

struct PayloadAndInput {
  bool abort = false;
  bool arm = false;
  bool fire = false;
  bool inhibit_people = false;
  bool inhibit_ground = false;
  bool inhibit_crowd = false;
  bool mcu_enable = false;  // independent MCU discrete; default fail-closed
};

struct PayloadAndOutput {
  bool flight_gate = false;
  bool effector_gate = false;
  bool mcu_gate = false;
  bool allow_arm = false;
  bool allow_fire = false;
};

McuInhibitOutput evaluate_mcu_inhibit(const McuInhibitInput& in,
                                      const McuInhibitConfig& cfg = {});

/// Series AND of payload_proxy software gates and the MCU ENABLE discrete.
/// Either false or missing MCU → no arm, no fire.
PayloadAndOutput evaluate_payload_and(const PayloadAndInput& in);

inline bool mcu_reason_set(uint8_t bits, McuInhibitReason r) {
  return (bits & static_cast<uint8_t>(r)) != 0;
}

std::string mcu_reason_string(uint8_t reason_bits);

}  // namespace cuas
