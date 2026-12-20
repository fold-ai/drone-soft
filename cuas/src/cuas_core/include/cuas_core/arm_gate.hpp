#pragma once

#include "cuas_core/types.hpp"

#include <optional>
#include <string>

namespace cuas {

struct ArmDecision {
  bool accepted = false;
  std::string reason;
};

bool designation_valid(const Designation& d);

ArmDecision evaluate_arm(const std::optional<Designation>& designation, uint64_t requested_track_id);

}  // namespace cuas
