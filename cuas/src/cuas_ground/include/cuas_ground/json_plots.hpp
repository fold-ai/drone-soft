#pragma once

#include "cuas_ground/radar_plot.hpp"

#include <string>
#include <string_view>
#include <vector>

namespace cuas_ground {

/// Simple JSON plots for SIL / vendor-SDK stand-in.
/// One object, an array of objects, {"plots":[...]}, or NDJSON.
/// Keys: track_id, seq, t_valid_s, n/e/d, vn/ve/vd, range_m, az_rad, el_rad,
/// range_rate_mps, snr_db, sigma_m, class|classification (uas|bird|unknown|friendly|person).
bool parse_json_plots(std::string_view text, std::vector<RadarPlot>* out);

std::string encode_json_plot(const RadarPlot& plot);

}  // namespace cuas_ground
