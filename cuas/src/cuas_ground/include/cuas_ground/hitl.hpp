#pragma once

#include <cstdint>
#include <string>

namespace cuas_ground {

/// OperatorCommand.command values (cuas_msgs/OperatorCommand).
enum class HitlCommand : uint8_t {
  None = 0,
  Designate = 1,
  Arm = 2,
  Abort = 3,
  Inhibit = 4,
  ClearInhibit = 5,
  Fire = 6,      // HITL-gated; net/inert only — never EMP/HPM
  Watchdog = 7,  // 5 Hz dead-man
  Rtb = 8,       // return-to-base; same safing as abort, Mode::Rtb on air
  Reset = 9,     // SIL restow: clear designation/arm/abort, canister STOWED
};

struct HitlState {
  bool designated = false;
  bool arm_requested = false;
  bool abort_latched = false;
  bool rtb_latched = false;
  bool inhibit_latched = false;
  bool inhibit_people = false;
  bool inhibit_ground = false;
  bool site_clear = true;
  bool deadman_held = false;
  bool deadman_ok = false;
  bool kill_latched = false;
  double last_deadman_s = 0.0;
  std::string abort_note;
  uint8_t pending_command = 0;
  std::string pending_note;
};

class HitlController {
 public:
  explicit HitlController(double deadman_timeout_s = 0.40) : deadman_timeout_s_(deadman_timeout_s) {}

  const HitlState& state() const { return s_; }

  void mark_designated() { s_.designated = true; }

  void mark_arm_requested() { s_.arm_requested = true; }

  /// SIL restow: idle station, FIRE gated, no abort latch.
  void reset() {
    s_ = HitlState{};
    s_.site_clear = true;
    s_.pending_command = static_cast<uint8_t>(HitlCommand::Reset);
    s_.pending_note = "SIL reset";
  }

  /// Abort always latches. Works with or without designation.
  void abort(const char* note) {
    s_.abort_latched = true;
    s_.abort_note = note ? note : "operator abort";
    s_.pending_command = static_cast<uint8_t>(HitlCommand::Abort);
    s_.pending_note = s_.abort_note;
    s_.deadman_held = false;
    s_.deadman_ok = false;
  }

  /// RTB: abort-equivalent safing plus OperatorCommand=8 for the air radio.
  void rtb(const char* note) {
    abort(note ? note : "operator RTB");
    s_.rtb_latched = true;
    s_.pending_command = static_cast<uint8_t>(HitlCommand::Rtb);
    s_.pending_note = s_.abort_note;
  }

  void note_fire() {
    s_.pending_command = static_cast<uint8_t>(HitlCommand::Fire);
    s_.pending_note = "HITL fire net/inert";
    s_.kill_latched = true;
  }

  void set_inhibit_people(bool v) {
    s_.inhibit_people = v;
    if (v) {
      s_.inhibit_latched = true;
      s_.pending_command = static_cast<uint8_t>(HitlCommand::Inhibit);
      s_.pending_note = "inhibit_people";
    }
  }

  void set_inhibit_ground(bool v) {
    s_.inhibit_ground = v;
    if (v) {
      s_.inhibit_latched = true;
      s_.pending_command = static_cast<uint8_t>(HitlCommand::Inhibit);
      s_.pending_note = "inhibit_ground";
    }
  }

  void set_inhibit_latch(bool v) {
    s_.inhibit_latched = v;
    s_.pending_command =
        static_cast<uint8_t>(v ? HitlCommand::Inhibit : HitlCommand::ClearInhibit);
    s_.pending_note = v ? "operator inhibit" : "clear inhibit";
    if (!v) {
      s_.inhibit_people = false;
      s_.inhibit_ground = false;
    }
  }

  void set_site_clear(bool v) { s_.site_clear = v; }

  void set_deadman(bool held, double t_now) {
    s_.deadman_held = held;
    if (held) {
      s_.last_deadman_s = t_now;
      s_.deadman_ok = true;
    }
  }

  /// Returns true if this tick newly latched abort (dead-man timeout).
  bool tick(double t_now) {
    if (s_.abort_latched) {
      s_.deadman_ok = false;
      return false;
    }
    if (s_.deadman_held && s_.last_deadman_s > 0.0 &&
        (t_now - s_.last_deadman_s) <= deadman_timeout_s_) {
      s_.deadman_ok = true;
      return false;
    }
    s_.deadman_ok = false;
    if (s_.designated && s_.last_deadman_s > 0.0 &&
        (t_now - s_.last_deadman_s) > deadman_timeout_s_) {
      abort("dead-man timeout");
      return true;
    }
    return false;
  }

  uint8_t take_pending_command(std::string* note) {
    const uint8_t c = s_.pending_command;
    if (note) {
      *note = s_.pending_note;
    }
    s_.pending_command = 0;
    s_.pending_note.clear();
    return c;
  }

  bool fire_blocked() const {
    return s_.abort_latched || s_.inhibit_latched || s_.inhibit_people || s_.inhibit_ground ||
           !s_.site_clear || !s_.deadman_ok;
  }

 private:
  double deadman_timeout_s_;
  HitlState s_;
};

}  // namespace cuas_ground
