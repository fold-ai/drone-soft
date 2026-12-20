#include "cuas_core/canister.hpp"

namespace cuas {

CanisterOutput CanisterMachine::step(const CanisterInput& in) {
  CanisterOutput o;
  auto fill = [&](const char* reason) {
    o.phase = phase_;
    o.reason = reason;
    o.gps_ok = gps_ok_;
    o.att_ok = att_ok_;
    o.hatch_open = (phase_ == CanisterPhase::HatchOpen || phase_ == CanisterPhase::Eject ||
                    phase_ == CanisterPhase::Airborne);
    o.airborne = (phase_ == CanisterPhase::Airborne);
    o.launch_permitted = in.designated && in.deadman_ok && in.arm_requested && !in.abort_latched &&
                         !in.inhibit;
    o.allow_offboard = o.airborne;
    o.eject_vd_mps = (phase_ == CanisterPhase::Eject) ? cfg_.eject_vd_mps : 0.0;
    return o;
  };

  if (in.operator_abort || in.abort_latched) {
    phase_ = CanisterPhase::Abort;
    return fill("canister abort; stay stowed (NET/INERT)");
  }

  switch (phase_) {
    case CanisterPhase::Stowed:
      phase_ = CanisterPhase::Init;
      init_start_s_ = in.t_s;
      return fill("GPS/attitude init in tube");

    case CanisterPhase::Init: {
      if (init_start_s_ < 0.0) {
        init_start_s_ = in.t_s;
      }
      const bool timed = (in.t_s - init_start_s_) >= cfg_.t_init_s;
      gps_ok_ = in.gps_ok || timed;
      att_ok_ = in.att_ok || timed;
      if (gps_ok_ && att_ok_) {
        phase_ = CanisterPhase::Ready;
        return fill("nav ready; hatch closed");
      }
      return fill("waiting GPS/attitude");
    }

    case CanisterPhase::Ready:
      if (in.designated && in.deadman_ok && in.arm_requested && !in.inhibit) {
        phase_ = CanisterPhase::HatchOpen;
        hatch_start_s_ = in.t_s;
        return fill("HITL ARM; opening hatch");
      }
      return fill("ready; waiting designate+dead-man+ARM");

    case CanisterPhase::HatchOpen:
      if (hatch_start_s_ < 0.0) {
        hatch_start_s_ = in.t_s;
      }
      if ((in.t_s - hatch_start_s_) >= cfg_.t_hatch_s) {
        phase_ = CanisterPhase::Eject;
        eject_start_s_ = in.t_s;
        return fill("hatch open; vertical eject");
      }
      return fill("hatch opening");

    case CanisterPhase::Eject:
      if (eject_start_s_ < 0.0) {
        eject_start_s_ = in.t_s;
      }
      if ((in.t_s - eject_start_s_) >= cfg_.t_eject_s) {
        phase_ = CanisterPhase::Airborne;
        return fill("clear of tube; PX4 offboard");
      }
      return fill("rail/boost eject");

    case CanisterPhase::Airborne:
      return fill("airborne; PX4 offboard");

    case CanisterPhase::Abort:
      return fill("canister abort");
  }

  return fill("unknown");
}

}  // namespace cuas
