#pragma once

#include "cuas_ground/radar_plot.hpp"

#include "cuas_core/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace cuas_ground {

struct IngestConfig {
  double stale_horizon_s = kStaleHorizonS;
  double default_sigma_m = kUasSigmaDefaultM;
  bool drop_stale = true;
  int time_sync_quality = 3;
};

/// Clamp UAS plot/track position 1σ into the 1–3 m SIL band (EchoShield-class).
double clamp_uas_sigma_m(double sigma_m);

/// Polar (range, az, el) → site NED, radar at origin.
bool polar_to_ned(const RadarPlot& plot, cuas::Vec3* p_ned);

/// Fill cartesian from polar (or keep cartesian). Returns false if no position.
bool resolve_position(RadarPlot* plot);

/// Convert a resolved plot to TrackUpdate. t_valid is sensor time, never receive time.
/// Stale plots (t_receive − t_valid > horizon) are dropped when cfg.drop_stale.
std::optional<cuas::TrackUpdate> plot_to_track(const RadarPlot& plot, double t_receive_s,
                                               const IngestConfig& cfg = {});

/// Auto-detect JSON vs ASTERIX CAT 048/062 in one datagram / buffer.
bool ingest_bytes(const uint8_t* data, size_t n, std::vector<RadarPlot>* out);

inline bool ingest_bytes(std::string_view text, std::vector<RadarPlot>* out) {
  return ingest_bytes(reinterpret_cast<const uint8_t*>(text.data()), text.size(), out);
}

}  // namespace cuas_ground
