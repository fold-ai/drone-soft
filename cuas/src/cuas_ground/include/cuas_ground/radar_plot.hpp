#pragma once

#include "cuas_core/types.hpp"

#include <cstdint>

namespace cuas_ground {

/// Normalized radar plot / track (CAT 048 plot, CAT 062 track, or JSON).
/// Sensor time lives in t_valid_s; t_receive_s is ingest wall time. Never guide on receive time.
struct RadarPlot {
  uint64_t track_id = 0;
  uint32_t plot_seq = 0;
  double t_valid_s = 0.0;
  double t_receive_s = 0.0;

  bool polar_valid = false;
  double range_m = 0.0;
  double az_rad = 0.0;  // from North toward East (same as cuas::los_from_az_el)
  double el_rad = 0.0;

  bool cartesian_valid = false;
  cuas::Vec3 p_ned = cuas::Vec3::Zero();

  bool velocity_valid = false;
  cuas::Vec3 v_ned = cuas::Vec3::Zero();

  bool doppler_valid = false;
  double range_rate_mps = 0.0;

  float snr_db = 0.f;
  float rcs_dbsm = 0.f;
  double sigma_m = 0.0;  // 0 → ingest default; SIL UAS is 1–3 m

  cuas::Classification classification = cuas::Classification::Unknown;
  cuas::TrackQuality quality = cuas::TrackQuality::Confirmed;

  uint8_t sac = 0;
  uint8_t sic = 0;
  uint16_t asterix_cat = 0;  // 48, 62, or 0 for JSON
  bool stale = false;
};

inline constexpr double kStaleHorizonS = 0.5;
inline constexpr double kOosmHorizonS = 0.40;  // Bar-Shalom 1-step lag buffer
inline constexpr double kUasSigmaMinM = 1.0;
inline constexpr double kUasSigmaMaxM = 3.0;
inline constexpr double kUasSigmaDefaultM = 2.0;
inline constexpr uint16_t kAsterixUdpPort = 45210;
/// Rural NYPD SIL site origin (WGS-84) for CAT 062 I062/105 → NED.
inline constexpr double kDefaultSiteLatDeg = 41.3915;
inline constexpr double kDefaultSiteLonDeg = -74.6872;

}  // namespace cuas_ground
