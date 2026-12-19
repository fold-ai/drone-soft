#pragma once

#include "cuas_core/types.hpp"

namespace cuas {

/// Mid-course PN / APN toward a predicted intercept. Terminal uses seeker-referenced LOS.
/// Success metric is predicted miss vs the black-box disable envelope, not kinetic hit.
GuidanceCommand compute_guidance(const Ownship& own, const FusionOutput& tgt,
                                 const GuidanceConfig& cfg, Mode mode,
                                 const SeekerMeasurement* seeker);

GuidanceCommand hover_at(const Ownship& own, const Vec3& p_des, const GuidanceConfig& cfg);

GuidanceCommand rtb_command(const Ownship& own, const Vec3& pad_ned, const GuidanceConfig& cfg);

}  // namespace cuas
