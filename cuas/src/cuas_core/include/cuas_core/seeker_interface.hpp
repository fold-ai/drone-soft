#pragma once

#include "cuas_core/types.hpp"

#include <optional>
#include <random>

namespace cuas {

/// Clean interface for a real EO/IR camera node to implement later.
class SeekerInterface {
 public:
  virtual ~SeekerInterface() = default;
  virtual SeekerMeasurement sample(double t_s, const Ownship& own,
                                   const std::optional<KinematicState>& truth_target) = 0;
};

struct MockEoIrConfig {
  double fov_az_rad = 0.35;
  double fov_el_rad = 0.26;
  double lock_range_m = 60.0;
  double min_range_m = 0.5;
  double range_noise_m = 0.3;
  double angle_noise_rad = 0.002;
  unsigned seed = 1;
  bool gimbal_slaved = true;
  /// Fail-closed: SIL camera FOV is invalid in the tube until AIRBORNE.
  bool tube_fov_clear = true;
};

class MockEoIrSeeker : public SeekerInterface {
 public:
  explicit MockEoIrSeeker(MockEoIrConfig cfg = {});
  SeekerMeasurement sample(double t_s, const Ownship& own,
                           const std::optional<KinematicState>& truth_target) override;
  void set_tube_fov_clear(bool clear) { cfg_.tube_fov_clear = clear; }

 private:
  MockEoIrConfig cfg_;
  std::mt19937 rng_;
};

}  // namespace cuas
