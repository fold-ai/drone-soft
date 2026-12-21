#pragma once

// Ground plot-to-track: GNN association, IMM-EKF, 500 ms stale-drop, 400 ms OOSM, UAS/bird/person.
// Feeds the COP Tracks list and the designate-before-launch table.

#include "cuas_core/types.hpp"
#include "cuas_ground/imm_ekf.hpp"
#include "cuas_ground/radar_plot.hpp"
#include "cuas_ground/radar_source.hpp"

#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace cuas_ground {

struct TrackerConfig {
  double stale_horizon_s = kStaleHorizonS;
  double oosm_horizon_s = kOosmHorizonS;
  bool enable_oosm = true;
  double coast_s = 1.5;
  double drop_s = 3.0;
  double gate_chi2 = 16.0;  // 3-DoF ~0.999
  double default_sigma_m = kUasSigmaDefaultM;
  int confirm_hits = 2;
};

struct FusedGroundTrack {
  uint64_t track_id = 0;
  cuas::Classification classification = cuas::Classification::Unknown;
  cuas::KinematicState state;
  cuas::Mat6 covariance = cuas::Mat6::Identity();
  cuas::TrackQuality quality = cuas::TrackQuality::Confirmed;
  float snr_db = 0.f;
  float age_since_plot_s = 0.f;
  uint32_t plot_seq = 0;
  double t_valid_s = 0.0;
  double t_update_s = 0.0;
  int hits = 0;
  std::array<double, 3> imm_mu{{0.8, 0.15, 0.05}};
  bool tentative = true;
};

/// Kinematic class when the radar/operator hint is Unknown.
cuas::Classification classify_kinematics(const cuas::KinematicState& s, float snr_db,
                                         cuas::Classification hint);

StationPlot station_from_radar(const RadarPlot& p);
RadarPlot radar_from_station(const StationPlot& p);

class GroundTracker {
 public:
  GroundTracker() : GroundTracker(TrackerConfig{}) {}
  explicit GroundTracker(TrackerConfig cfg);

  void ingest_radar(const RadarPlot& plot, double t_receive_s);
  void ingest_station(const StationPlot& plot, double t_now);
  void ingest_station_batch(const std::vector<StationPlot>& plots, double t_now);
  void tick(double t_now);

  std::vector<FusedGroundTrack> tracks() const;
  const FusedGroundTrack* find(uint64_t id) const;
  void clear();

  const TrackerConfig& config() const { return cfg_; }

 private:
  struct Slot {
    FusedGroundTrack tr;
    ImmEkf imm;
    bool updated_this_scan = false;
  };

  uint64_t associate(const RadarPlot& plot, double t_now) const;
  void apply_update(Slot* s, const RadarPlot& plot, double t_receive_s);
  void birth(const RadarPlot& plot, double t_receive_s);

  TrackerConfig cfg_;
  std::unordered_map<uint64_t, Slot> slots_;
  uint64_t next_id_ = 1000;
  bool in_batch_ = false;
};

}  // namespace cuas_ground
