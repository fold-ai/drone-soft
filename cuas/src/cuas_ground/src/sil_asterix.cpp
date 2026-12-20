#include "cuas_ground/sil_asterix.hpp"

#include "cuas_ground/json_plots.hpp"
#include "cuas_ground/radar_ingest.hpp"
#include "cuas_ground/tracker.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <sstream>
#include <thread>

namespace cuas_ground {

SilWire sil_wire_from_name(std::string_view name) {
  if (name == "48" || name == "cat048" || name == "cat48" || name == "048") {
    return SilWire::Cat048;
  }
  if (name == "json" || name == "JSON") {
    return SilWire::Json;
  }
  return SilWire::Cat062;
}

void apply_sil_class_hint(RadarPlot* plot) {
  if (!plot || plot->classification != cuas::Classification::Unknown) {
    return;
  }
  if (plot->track_id == SyntheticRadar::kDroneId) {
    plot->classification = cuas::Classification::Uas;
  } else if (plot->track_id == SyntheticRadar::kBirdId) {
    plot->classification = cuas::Classification::Bird;
  } else if (plot->track_id == SyntheticRadar::kPersonId) {
    plot->classification = cuas::Classification::Person;
  }
}

std::vector<uint8_t> encode_sil_datagram(const std::vector<RadarPlot>& plots, SilWire wire) {
  if (plots.empty()) {
    return {};
  }
  if (wire == SilWire::Json) {
    std::ostringstream o;
    o << "{\"plots\":[";
    for (size_t i = 0; i < plots.size(); ++i) {
      if (i > 0) {
        o << ",";
      }
      o << encode_json_plot(plots[i]);
    }
    o << "]}";
    const auto s = o.str();
    return std::vector<uint8_t>(s.begin(), s.end());
  }
  std::vector<std::vector<uint8_t>> recs;
  recs.reserve(plots.size());
  for (const auto& p : plots) {
    recs.push_back(wire == SilWire::Cat048 ? encode_cat048(p) : encode_cat062(p));
  }
  return concat_asterix(recs);
}

SilUdpRadarSource::SilUdpRadarSource() : SilUdpRadarSource(Config{}) {}

SilUdpRadarSource::SilUdpRadarSource(Config cfg)
    : cfg_(cfg),
      truth_(cfg.truth),
      sil_([&] {
        SilRadarConfig s;
        s.uas_track_id = SyntheticRadar::kDroneId;
        s.bird_track_id = SyntheticRadar::kBirdId;
        s.person_track_id = SyntheticRadar::kPersonId;
        s.uas_sigma_m = cfg.uas_sigma_m;
        s.seed = cfg.seed;
        return s;
      }()),
      rx_(cfg.bind_port) {
  tx_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (tx_fd_ >= 0) {
    const int flags = ::fcntl(tx_fd_, F_GETFL, 0);
    ::fcntl(tx_fd_, F_SETFL, flags | O_NONBLOCK);
  }
}

SilUdpRadarSource::~SilUdpRadarSource() {
  if (tx_fd_ >= 0) {
    ::close(tx_fd_);
  }
}

void SilUdpRadarSource::set_dropout(uint64_t track_id, bool drop) { truth_.set_dropout(track_id, drop); }

std::vector<RadarPlot> SilUdpRadarSource::sample_scan(double t_now) {
  const auto truth_plots = truth_.poll(t_now);
  std::vector<RadarPlot> noisy;
  noisy.reserve(truth_plots.size());
  for (const auto& sp : truth_plots) {
    if (sp.track_id == SyntheticRadar::kDroneId) {
      noisy.push_back(sil_.inject_uas(sp.state, sp.t_valid_s, sp.plot_seq));
    } else if (sp.track_id == SyntheticRadar::kBirdId && cfg_.inject_bird) {
      noisy.push_back(sil_.inject_bird(sp.state, sp.t_valid_s, sp.plot_seq));
    } else if (sp.track_id == SyntheticRadar::kPersonId && cfg_.inject_person) {
      noisy.push_back(sil_.inject_person(sp.state, sp.t_valid_s, sp.plot_seq));
    }
  }
  return noisy;
}

bool SilUdpRadarSource::send_bytes(const std::vector<uint8_t>& bytes) {
  if (tx_fd_ < 0 || bytes.empty() || !rx_.ok()) {
    return false;
  }
  sockaddr_in dest{};
  dest.sin_family = AF_INET;
  dest.sin_port = htons(rx_.bound_port());
  dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const ssize_t n = ::sendto(tx_fd_, bytes.data(), bytes.size(), 0,
                             reinterpret_cast<sockaddr*>(&dest), sizeof(dest));
  return n == static_cast<ssize_t>(bytes.size());
}

std::vector<uint8_t> SilUdpRadarSource::encode_scan(double t_now) {
  return encode_sil_datagram(sample_scan(t_now), cfg_.wire);
}

std::vector<uint8_t> SilUdpRadarSource::emit_scan(double t_now) {
  auto bytes = encode_scan(t_now);
  send_bytes(bytes);
  return bytes;
}

std::vector<StationPlot> SilUdpRadarSource::poll(double t_now) {
  emit_scan(t_now);
  auto plots = rx_.poll(t_now);
  for (int i = 0; i < 8 && plots.empty(); ++i) {
    std::this_thread::sleep_for(std::chrono::microseconds(250));
    auto more = rx_.poll(t_now);
    plots.insert(plots.end(), more.begin(), more.end());
  }
  const double uas_s = clamp_uas_sigma_m(cfg_.uas_sigma_m);
  for (auto& sp : plots) {
    RadarPlot tmp = radar_from_station(sp);
    apply_sil_class_hint(&tmp);
    sp.class_hint = tmp.classification;
    if (tmp.classification == cuas::Classification::Uas) {
      const double s2 = uas_s * uas_s;
      sp.covariance = cuas::Mat6::Identity();
      for (int i = 0; i < 3; ++i) {
        sp.covariance(i, i) = s2;
        sp.covariance(i + 3, i + 3) = std::max(0.25, s2);
      }
    }
  }
  return plots;
}

}  // namespace cuas_ground
