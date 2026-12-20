#pragma once

#include "cuas_core/types.hpp"

namespace cuas {

class ModeMachine {
 public:
  explicit ModeMachine(ModeConfig cfg = {});

  void reset();

  ModeOutput step(const ModeInput& in);

  Mode mode() const { return mode_; }
  bool armed() const { return armed_; }

 private:
  ModeConfig cfg_;
  Mode mode_ = Mode::Idle;
  bool armed_ = false;
  double coast_start_s_ = -1.0;
  double terminal_lost_start_s_ = -1.0;
  double seeker_coast_start_s_ = -1.0;
  double reacquire_start_s_ = -1.0;
};

}  // namespace cuas
