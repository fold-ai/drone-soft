#include "cuas_ground/radar_ingest.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/asterix.hpp"
#include "cuas_ground/json_plots.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_ground {

double clamp_uas_sigma_m(double sigma_m) {
  if (!std::isfinite(sigma_m) || sigma_m <= 0.0) {
    return kUasSigmaDefaultM;
  }
  return std::clamp(sigma_m, kUasSigmaMinM, kUasSigmaMaxM);
}

bool polar_to_ned(const RadarPlot& plot, cuas::Vec3* p_ned) {
  if (!p_ned || !plot.polar_valid || !std::isfinite(plot.range_m) || plot.range_m <= 0.0) {
    return false;
  }
  if (!std::isfinite(plot.az_rad) || !std::isfinite(plot.el_rad)) {
    return false;
  }
  *p_ned = cuas::los_from_az_el(plot.az_rad, plot.el_rad) * plot.range_m;
  return cuas::is_finite(*p_ned);
}

bool resolve_position(RadarPlot* plot) {
  if (!plot) {
    return false;
  }
  if (plot->cartesian_valid && cuas::is_finite(plot->p_ned)) {
    if (!plot->polar_valid) {
      cuas::az_el_from_los(plot->p_ned, plot->az_rad, plot->el_rad);
      plot->range_m = plot->p_ned.norm();
      plot->polar_valid = plot->range_m > 1e-6;
    }
    return true;
  }
  cuas::Vec3 p;
  if (!polar_to_ned(*plot, &p)) {
    return false;
  }
  plot->p_ned = p;
  plot->cartesian_valid = true;
  return true;
}

std::optional<cuas::TrackUpdate> plot_to_track(const RadarPlot& plot_in, double t_receive_s,
                                               const IngestConfig& cfg) {
  RadarPlot plot = plot_in;
  if (plot.track_id == 0) {
    return std::nullopt;
  }
  if (!resolve_position(&plot) || !cuas::is_finite(plot.p_ned)) {
    return std::nullopt;
  }
  if (plot.velocity_valid && !cuas::is_finite(plot.v_ned)) {
    plot.velocity_valid = false;
  }
  plot.t_receive_s = t_receive_s;
  const double age = t_receive_s - plot.t_valid_s;
  plot.stale = std::isfinite(age) && age > cfg.stale_horizon_s;
  if (plot.stale && cfg.drop_stale) {
    return std::nullopt;
  }

  cuas::TrackUpdate u;
  u.track_id = plot.track_id;
  u.seq = plot.plot_seq;
  u.t_valid_s = plot.t_valid_s;
  u.t_sent_s = t_receive_s;
  u.t_receive_s = t_receive_s;
  u.frame = cuas::Frame::Ned;
  u.state.p = plot.p_ned;
  if (plot.velocity_valid && cuas::is_finite(plot.v_ned)) {
    u.state.v = plot.v_ned;
  } else if (plot.doppler_valid) {
    const double n = plot.p_ned.norm();
    if (n > 1e-3) {
      u.state.v = (plot.p_ned / n) * plot.range_rate_mps;
    }
  }
  u.state.accel_valid = false;
  u.quality = plot.stale ? cuas::TrackQuality::Coasting : plot.quality;
  u.classification = plot.classification;
  u.snr_db = plot.snr_db;
  u.age_since_plot_s = static_cast<float>(std::max(0.0, age));
  u.time_sync_quality = cfg.time_sync_quality;
  u.engage_authorized = plot.classification == cuas::Classification::Uas && !plot.stale;

  double sigma = plot.sigma_m > 0.0 ? plot.sigma_m : cfg.default_sigma_m;
  if (plot.classification == cuas::Classification::Uas) {
    sigma = clamp_uas_sigma_m(sigma);
  } else if (!std::isfinite(sigma) || sigma <= 0.0) {
    sigma = kUasSigmaDefaultM;
  }
  const double s2 = sigma * sigma;
  u.covariance = cuas::Mat6::Identity();
  for (int i = 0; i < 3; ++i) {
    u.covariance(i, i) = s2;
    u.covariance(i + 3, i + 3) = std::max(0.25, s2);
  }
  return u;
}

bool ingest_bytes(const uint8_t* data, size_t n, std::vector<RadarPlot>* out) {
  if (!data || !out || n == 0) {
    return false;
  }
  size_t i = 0;
  while (i < n && (data[i] == ' ' || data[i] == '\n' || data[i] == '\r' || data[i] == '\t')) {
    ++i;
  }
  if (i >= n) {
    return false;
  }
  const uint8_t lead = data[i];
  if (lead == '{' || lead == '[') {
    const std::string_view text(reinterpret_cast<const char*>(data + i), n - i);
    return parse_json_plots(text, out);
  }
  auto looks_asterix = [](const uint8_t* p, size_t m) {
    if (m < 3) {
      return false;
    }
    const uint16_t len = static_cast<uint16_t>((uint16_t(p[1]) << 8) | p[2]);
    return len >= 4 && static_cast<size_t>(len) <= m;
  };
  if (looks_asterix(data + i, n - i)) {
    return decode_asterix(data + i, n - i, out, nullptr);
  }
  // Some stacks prepend a 16-bit length; try CAT at offset 2.
  if (n - i >= 5 && looks_asterix(data + i + 2, n - i - 2)) {
    return decode_asterix(data + i + 2, n - i - 2, out, nullptr);
  }
  return false;
}

}  // namespace cuas_ground
