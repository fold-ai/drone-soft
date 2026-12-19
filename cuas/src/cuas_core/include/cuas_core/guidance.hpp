#pragma once

#include "cuas_core/types.hpp"

namespace cuas {

/// Mid-course PN / APN toward a predicted intercept. Terminal uses seeker-referenced LOS.
/// Success metric is predicted miss vs the black-box disable envelope, not kinetic hit.
///
/// Not ArduPilot GUIDED IBVS (`onboard/companion/src/image_homing.cpp` bank/pitch).
/// PX4 terminal law is True PN/APN, accel-only (NaN p/v). IBVS is keep-in-FOV only.
GuidanceCommand compute_guidance(const Ownship& own, const FusionOutput& tgt,
                                 const GuidanceConfig& cfg, Mode mode,
                                 const SeekerMeasurement* seeker);

GuidanceCommand hover_at(const Ownship& own, const Vec3& p_des, const GuidanceConfig& cfg);

GuidanceCommand rtb_command(const Ownship& own, const Vec3& pad_ned, const GuidanceConfig& cfg);

}  // namespace cuas
