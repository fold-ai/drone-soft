#include "cuas_core/mode_machine.hpp"

namespace cuas {

ModeMachine::ModeMachine(ModeConfig cfg) : cfg_(cfg) {}

void ModeMachine::reset() {
  mode_ = Mode::Idle;
  armed_ = false;
  coast_start_s_ = -1.0;
  terminal_lost_start_s_ = -1.0;
  seeker_coast_start_s_ = -1.0;
  reacquire_start_s_ = -1.0;
}

ModeOutput ModeMachine::step(const ModeInput& in) {
  ModeOutput o;
  const bool flying = armed_ && mode_ != Mode::Idle && mode_ != Mode::Designated;
  const bool canister_seeker_ok = !in.canister_required || in.canister_airborne;
  // Hold lock through endgame. r_seeker_min_m is an acquire gate, not a breaklock.
  const bool seeker_lock_held = in.seeker_lock && canister_seeker_ok && !in.seeker_ambiguous &&
                                !in.class_person && !in.class_bird && in.class_uas &&
                                in.seeker_quality >= cfg_.min_seeker_quality;
  const bool seeker_acq = seeker_lock_held && in.seeker_range_m <= cfg_.r_seeker_m &&
                          in.seeker_range_m >= cfg_.r_seeker_min_m;
  auto fill = [&](const char* reason) {
    o.mode = mode_;
    o.reason = reason;
    o.allow_offboard = armed_ && mode_ != Mode::Idle &&
                       (!in.canister_required || in.canister_airborne);
    o.rtb = (mode_ == Mode::Abort || mode_ == Mode::Rtb);
    o.abort_effector = o.rtb;
    const bool coasting = mode_ == Mode::CoastUplink || mode_ == Mode::CoastSeeker ||
                          mode_ == Mode::Reacquire;
    o.arm_effector = (mode_ == Mode::Terminal || mode_ == Mode::EngageWindow) && !o.rtb;
    o.fire_ok = (mode_ == Mode::EngageWindow) && seeker_lock_held && !in.class_bird &&
                !in.class_person && !in.seeker_ambiguous && in.fusion_ok;
    if (cfg_.no_fire_if_coasting && coasting) {
      o.fire_ok = false;
      o.arm_effector = false;
    }
    return o;
  };

  auto abort = [&](const char* why) {
    mode_ = Mode::Abort;
    armed_ = true;
    return fill(why);
  };
  const bool inhibit_clear = !in.inhibit_people && !in.inhibit_ground && !in.class_person;
  // Dual AND for MIDCOURSE→TERMINAL (architecture §2.2). Coast may still hand to seeker.
  const bool handover_ok = seeker_acq && in.capture_ok && in.class_uas && inhibit_clear &&
                           !in.class_bird && in.fusion_ok;
  const bool terminal_ready = handover_ok && in.uplink_fresh;
  const bool in_envelope = in.predicted_miss_inside_envelope && in.range_m <= cfg_.r_engage_m &&
                           !in.class_bird && !in.class_person;

  if (mode_ != Mode::Idle && (in.operator_abort || in.operator_inhibit)) {
    return abort(in.operator_abort ? "operator abort" : "operator inhibit");
  }
  if (flying && (in.inhibit_people || in.class_person)) {
    return abort("inhibit_people");
  }
  if (flying && in.inhibit_ground) {
    return abort("inhibit_ground");
  }
  if (flying && !in.geofence_ok) {
    return abort("geofence");
  }
  if (flying && !in.intercept_in_fence) {
    return abort("predicted intercept outside geofence");
  }
  // Mid-course only: once on seeker LOS, keep flying the endgame even if the
  // collision-triangle solver goes infeasible at short range.
  if (flying && !in.intercept_feasible && !terminal_guidance(mode_)) {
    return abort("kinematic intercept infeasible");
  }

  switch (mode_) {
    case Mode::Idle:
      if (in.has_valid_designation) {
        mode_ = Mode::Designated;
        return fill("target designated");
      }
      return fill("waiting for designation");

    case Mode::Designated:
      if (!in.has_valid_designation) {
        mode_ = Mode::Idle;
        armed_ = false;
        return fill("designation cleared");
      }
      if (in.arm_takeoff_granted) {
        armed_ = true;
        if (in.canister_required && !in.canister_airborne) {
          return fill("armed; waiting canister launch");
        }
        if (in.uplink_fresh) {
          mode_ = Mode::Midcourse;
          return fill("armed; mid-course on uplink");
        }
        return fill("armed; holding for uplink");
      }
      return fill("designated; arm/takeoff blocked until request");

    case Mode::Midcourse:
      if (terminal_ready) {
        mode_ = Mode::Terminal;
        terminal_lost_start_s_ = -1.0;
        seeker_coast_start_s_ = -1.0;
        return fill("seeker acquire AND PN capture; terminal");
      }
      // Lock-gated: do not enter the fire window on uplink envelope alone.
      if (!in.uplink_fresh) {
        mode_ = Mode::CoastUplink;
        coast_start_s_ = in.t_s;
        return fill("uplink stale; coast-on-predict");
      }
      return fill("mid-course PN on fused uplink");

    case Mode::CoastUplink:
      if (handover_ok || (seeker_lock_held && inhibit_clear && in.class_uas && !in.class_bird)) {
        mode_ = Mode::Terminal;
        return fill("seeker acquire during uplink coast; terminal");
      }
      if (in.uplink_fresh) {
        mode_ = Mode::Midcourse;
        coast_start_s_ = -1.0;
        return fill("uplink restored");
      }
      if (coast_start_s_ >= 0.0 && (in.t_s - coast_start_s_) > cfg_.t_coast_s) {
        return abort("lost-lock: uplink coast exceeded T_coast without seeker");
      }
      return fill("coasting on predicted track");

    case Mode::Terminal:
      if (!in.fusion_ok) {
        mode_ = Mode::CoastSeeker;
        seeker_coast_start_s_ = in.t_s;
        return fill("fusion quality fail-closed; COAST_SEEKER (no fire)");
      }
      if (!seeker_lock_held) {
        mode_ = Mode::CoastSeeker;
        seeker_coast_start_s_ = in.t_s;
        return fill("seeker lost; COAST_SEEKER (no fire)");
      }
      if (in_envelope) {
        mode_ = Mode::EngageWindow;
        return fill("terminal geometry inside disable envelope");
      }
      terminal_lost_start_s_ = -1.0;
      seeker_coast_start_s_ = -1.0;
      return fill("seeker-referenced TPN; uplink prior retained");

    case Mode::CoastSeeker:
      if (terminal_ready || seeker_lock_held) {
        mode_ = Mode::Terminal;
        seeker_coast_start_s_ = -1.0;
        return fill("seeker re-lock from coast");
      }
      if (seeker_coast_start_s_ < 0.0) {
        seeker_coast_start_s_ = in.t_s;
      }
      if ((in.t_s - seeker_coast_start_s_) > cfg_.t_coast_seeker_fallback_s) {
        mode_ = Mode::Reacquire;
        reacquire_start_s_ = in.t_s;
        return fill("coast expired; REACQUIRE gated by uplink LOS");
      }
      return fill("COAST_SEEKER; hold last lock, no fire");

    case Mode::Reacquire:
      if (terminal_ready || seeker_lock_held) {
        mode_ = Mode::Terminal;
        reacquire_start_s_ = -1.0;
        return fill("reacquired; terminal");
      }
      if (in.uplink_fresh) {
        // Cue still valid: keep yawing toward predicted LOS. Not lost forever.
        reacquire_start_s_ = in.t_s;
        return fill("REACQUIRE; yaw toward predicted LOS (uplink+last seeker), no fire");
      }
      if (reacquire_start_s_ < 0.0) {
        reacquire_start_s_ = in.t_s;
      }
      if ((in.t_s - reacquire_start_s_) > cfg_.t_acq_window_s) {
        return abort("lost-lock: reacquire window expired without uplink");
      }
      return fill("REACQUIRE; uplink stale, holding window");

    case Mode::EngageWindow:
      if (in.inhibit_people || in.class_person || in.inhibit_ground) {
        return abort("inhibit during engage window");
      }
      if (!in.fusion_ok) {
        mode_ = Mode::CoastSeeker;
        seeker_coast_start_s_ = in.t_s;
        return fill("fusion quality fail-closed in envelope; COAST_SEEKER (no fire)");
      }
      if (!seeker_lock_held) {
        mode_ = Mode::CoastSeeker;
        seeker_coast_start_s_ = in.t_s;
        return fill("seeker lost in envelope; COAST_SEEKER (no fire)");
      }
      if (!in_envelope) {
        mode_ = Mode::Terminal;
        return fill("left disable envelope");
      }
      return fill("engage window; HITL fire still required");

    case Mode::Abort:
      mode_ = Mode::Rtb;
      return fill("abort complete; RTB");

    case Mode::Rtb:
      return fill("return to pad");
  }

  return fill("unknown");
}

}  // namespace cuas
