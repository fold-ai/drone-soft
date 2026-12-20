#pragma once

#include "cuas_core/types.hpp"

#include <cstdint>
#include <string>

namespace cuas {

/// Ground canister / tube launch (SIL). Interceptor is stowed until HITL ARM.
/// NET/INERT only — no EMP/HPM.
enum class CanisterPhase : uint8_t {
  Stowed = 0,
  Init = 1,       // GPS + attitude while in the tube
  Ready = 2,      // nav ok, hatch closed
  HatchOpen = 3,  // hatch after designate + dead-man + ARM
  Eject = 4,      // vertical / rail boost
  Airborne = 5,   // PX4 offboard
  Abort = 6
};

inline const char* canister_phase_name(CanisterPhase p) {
  switch (p) {
    case CanisterPhase::Stowed: return "STOWED";
    case CanisterPhase::Init: return "INIT";
    case CanisterPhase::Ready: return "READY";
    case CanisterPhase::HatchOpen: return "HATCH_OPEN";
    case CanisterPhase::Eject: return "EJECT";
    case CanisterPhase::Airborne: return "AIRBORNE";
    case CanisterPhase::Abort: return "ABORT";
  }
  return "UNKNOWN";
}

/// Fail-closed tube FOV: no seeker lock until AIRBORNE (post-hatch, clear of tube).
/// STOWED / INIT / READY / HATCH_OPEN / EJECT / ABORT / unknown cannot lock.
inline bool canister_allows_seeker_lock(CanisterPhase p) {
  return p == CanisterPhase::Airborne;
}

/// Hatch opening is not enough: camera still sees tube/rail until airborne.
inline bool canister_allows_seeker_lock(bool hatch_open, bool airborne) {
  return airborne && hatch_open;
}

inline void apply_tube_fov_lock_gate(SeekerMeasurement& m, bool allow) {
  if (allow) {
    return;
  }
  m.locked = false;
  m.associated = false;
  m.associated_track_id = 0;
  m.quality = 0.0;
  m.confirm_hits = 0;
  m.in_fov = false;
}

struct CanisterConfig {
  double t_init_s = 0.35;   // GPS/attitude acquire in SIL
  double t_hatch_s = 0.25;  // hatch open dwell
  double t_eject_s = 0.40;  // boost / rail pulse
  double eject_vd_mps = -18.0;  // NED down (negative = up)
};

struct CanisterInput {
  double t_s = 0.0;
  bool designated = false;
  bool deadman_ok = false;
  bool arm_requested = false;
  bool abort_latched = false;
  bool operator_abort = false;
  bool inhibit = false;
  bool gps_ok = false;  // optional; SIL times out t_init_s if false
  bool att_ok = false;
};

struct CanisterOutput {
  CanisterPhase phase = CanisterPhase::Stowed;
  std::string reason;
  bool gps_ok = false;
  bool att_ok = false;
  bool hatch_open = false;
  bool airborne = false;
  bool launch_permitted = false;
  bool allow_offboard = false;
  double eject_vd_mps = 0.0;
};

class CanisterMachine {
 public:
  explicit CanisterMachine(CanisterConfig cfg = {}) : cfg_(cfg) {}

  void reset() {
    phase_ = CanisterPhase::Stowed;
    gps_ok_ = false;
    att_ok_ = false;
    init_start_s_ = -1.0;
    hatch_start_s_ = -1.0;
    eject_start_s_ = -1.0;
  }

  CanisterOutput step(const CanisterInput& in);

  CanisterPhase phase() const { return phase_; }
  const CanisterConfig& config() const { return cfg_; }

 private:
  CanisterConfig cfg_;
  CanisterPhase phase_ = CanisterPhase::Stowed;
  bool gps_ok_ = false;
  bool att_ok_ = false;
  double init_start_s_ = -1.0;
  double hatch_start_s_ = -1.0;
  double eject_start_s_ = -1.0;
};

}  // namespace cuas
