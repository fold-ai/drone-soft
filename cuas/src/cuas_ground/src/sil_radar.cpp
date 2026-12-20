#include "cuas_ground/sil_radar.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/radar_ingest.hpp"

#include <cmath>

namespace cuas_ground {

SilRadar::SilRadar(SilRadarConfig cfg) : cfg_(cfg), rng_(cfg.seed) {
  cfg_.uas_sigma_m = clamp_uas_sigma_m(cfg_.uas_sigma_m);
  cfg_.bird_sigma_m = clamp_uas_sigma_m(cfg_.bird_sigma_m);
}

double SilRadar::noise(double sigma) {
  std::normal_distribution<double> n(0.0, sigma);
  return n(rng_);
}

RadarPlot SilRadar::sample(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq,
                           uint64_t track_id, cuas::Classification cls, double sigma_m,
                           float snr_db) {
  RadarPlot p;
  p.track_id = track_id;
  p.plot_seq = seq;
  p.t_valid_s = t_valid_s;
  p.p_ned = truth.p + cuas::Vec3{noise(sigma_m), noise(sigma_m), noise(sigma_m)};
  p.cartesian_valid = true;
  p.v_ned = truth.v;
  p.velocity_valid = cuas::is_finite(truth.v);
  p.sigma_m = sigma_m;
  p.snr_db = snr_db;
  p.classification = cls;
  p.quality = cuas::TrackQuality::Confirmed;
  cuas::az_el_from_los(p.p_ned, p.az_rad, p.el_rad);
  p.range_m = p.p_ned.norm();
  p.polar_valid = p.range_m > 1e-6;
  if (p.polar_valid && p.velocity_valid) {
    const cuas::Vec3 los = p.p_ned / p.range_m;
    p.range_rate_mps = p.v_ned.dot(los);
    p.doppler_valid = true;
  }
  return p;
}

RadarPlot SilRadar::inject_uas(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq) {
  return sample(truth, t_valid_s, seq, cfg_.uas_track_id, cuas::Classification::Uas,
                cfg_.uas_sigma_m, cfg_.uas_snr_db);
}

RadarPlot SilRadar::inject_bird(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq) {
  return sample(truth, t_valid_s, seq, cfg_.bird_track_id, cuas::Classification::Bird,
                cfg_.bird_sigma_m, cfg_.bird_snr_db);
}

RadarPlot SilRadar::inject_person(const cuas::KinematicState& truth, double t_valid_s, uint32_t seq) {
  return sample(truth, t_valid_s, seq, cfg_.person_track_id, cuas::Classification::Person,
                cfg_.person_sigma_m, cfg_.person_snr_db);
}

}  // namespace cuas_ground
