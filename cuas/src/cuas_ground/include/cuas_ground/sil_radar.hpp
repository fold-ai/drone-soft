#pragma once

#include "cuas_ground/radar_plot.hpp"

#include "cuas_core/types.hpp"

#include <cstdint>
#include <random>

namespace cuas_ground {

/// SIL radar: inject 1–3 m UAS tracks versus bird tracks (same radar, different class/id).
/// Bird class must not be deleted and must not go on the engage uplink.
struct SilRadarConfig {
  uint64_t uas_track_id = 42;
  uint64_t bird_track_id = 99;
  uint64_t person_track_id = 77;
  double uas_sigma_m = kUasSigmaDefaultM;
  double bird_sigma_m = 2.5;
  double person_sigma_m = 1.5;
  float uas_snr_db = 18.f;
  float bird_snr_db = 8.f;
  float person_snr_db = 6.f;
  uint32_t seed = 1;
};

class SilRadar {
 public:
  explicit SilRadar(SilRadarConfig cfg = {});

  RadarPlot inject_uas(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq);
  RadarPlot inject_bird(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq);
  RadarPlot inject_person(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq);

  const SilRadarConfig& config() const { return cfg_; }

 private:
  RadarPlot sample(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq,
                   uint64_t track_id, cuas::Classification cls, double sigma_m, float snr_db);
  double noise(double sigma);

  SilRadarConfig cfg_;
  std::mt19937 rng_;
};

}  // namespace cuas_ground
