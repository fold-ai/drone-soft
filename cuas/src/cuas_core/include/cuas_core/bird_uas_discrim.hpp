#pragma once

// Bird vs Group 1/2 UAS discriminator for the seeker lock path.
//
// Threat envelope: ~1×1 m to ~3×3 m UAS. Birds must not lock.
// SIL uses size, aspect, track smoothness, and speed — not wingbeat
// (de Jong SPIE 409914; wingbeat is a later IRST feature, not v1 SIL).
//
// Class head is YOLOX Program `uas|bird|person` (Halmstad-style labels,
// Svanström et al. Data in Brief 2021; Anti-UAV fake-target/DBC birds,
// Jiang et al. arXiv:2101.08466). Fuse with kinematics by geometric mean
// (OBSS Drone-vs-Bird, Coluccia et al. IEEE OJ-SP 2024). No Ultralytics.

#include "cuas_core/handover_gates.hpp"

#include <array>
#include <cstdint>

namespace cuas {

struct BirdUasObservation {
  double t_s = 0.0;
  double u = 0.0;
  double v = 0.0;
  double w = 0.0;
  double h = 0.0;
  double range_m = 0.0;
  double fx = 0.0;
  /// Inertial target speed from uplink |v|, not interceptor closing.
  double speed_mps = 0.0;
  uint8_t class_id = static_cast<uint8_t>(Classification::Unknown);
  double class_score = 0.0;
  double p_uas = 0.0;
  double p_bird = 0.0;
  double p_person = 0.0;
};

struct BirdUasVerdict {
  bool may_lock = false;
  Classification fused_class = Classification::Unknown;
  double length_m = 0.0;
  double aspect = 1.0;
  double p_uas = 0.0;
  double p_bird = 0.0;
  double score_size = 0.0;
  double score_aspect = 0.0;
  double score_smooth = 0.0;
  double score_speed = 0.0;
  double score_class = 0.0;
  double score_kinematics = 0.0;
  double score_fused = 0.0;
  const char* reason = "init";
};

/// Apparent characteristic length from bbox + uplink range (not fire range).
double apparent_length_m(double box_w_px, double box_h_px, double range_m, double fx);

/// max/min side; 1 = square Group 1/2 envelope.
double box_aspect(double box_w_px, double box_h_px);

class BirdUasDiscrim {
 public:
  void reset();
  BirdUasVerdict update(const BirdUasObservation& o, const HandoverGates& g);

 private:
  static constexpr int kHist = 8;
  struct Sample {
    double t_s = 0.0;
    double u = 0.0;
    double v = 0.0;
  };
  std::array<Sample, kHist> hist_{};
  int n_ = 0;
  int i_ = 0;

  void push_hist(double t_s, double u, double v);
  double smoothness_score() const;
};

}  // namespace cuas
