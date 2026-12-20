#include "cuas_ground/radar_source.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/asterix.hpp"
#include "cuas_ground/radar_ingest.hpp"
#include "cuas_ground/tracker.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

namespace cuas_ground {

SyntheticRadar::SyntheticRadar() : SyntheticRadar(Config{}) {}

SyntheticRadar::SyntheticRadar(Config cfg) {
  Truth drone;
  drone.id = kDroneId;
  drone.s.p = {cfg.drone_n, cfg.drone_e, cfg.drone_d};
  drone.s.v = {cfg.drone_vn, cfg.drone_ve, cfg.drone_vd};
  drone.cls = cuas::Classification::Uas;
  drone.snr_db = 18.f;

  Truth bird;
  bird.id = kBirdId;
  bird.s.p = {cfg.bird_n, cfg.bird_e, cfg.bird_d};
  bird.s.v = {cfg.bird_vn, cfg.bird_ve, cfg.bird_vd};
  bird.cls = cuas::Classification::Bird;
  bird.snr_db = 11.f;

  Truth person;
  person.id = kPersonId;
  person.s.p = {30.0, -10.0, -1.0};
  person.s.v = {0.4, 0.1, 0.0};
  person.cls = cuas::Classification::Person;
  person.snr_db = 6.f;

  truths_ = {drone, bird, person};
}

void SyntheticRadar::set_dropout(uint64_t track_id, bool drop) {
  for (auto& t : truths_) {
    if (t.id == track_id) {
      t.drop = drop;
    }
  }
}

bool SyntheticRadar::sil_radio_dropout(double elapsed_s, double dropout_after_s,
                                       double restore_after_s) {
  if (dropout_after_s <= 0.0 || elapsed_s < dropout_after_s) {
    return false;
  }
  if (restore_after_s > dropout_after_s && elapsed_s >= restore_after_s) {
    return false;
  }
  return true;
}

StationPlot SyntheticRadar::truth(uint64_t track_id) const {
  for (const auto& t : truths_) {
    if (t.id == track_id) {
      StationPlot p;
      p.track_id = t.id;
      p.state = t.s;
      p.class_hint = t.cls;
      p.snr_db = t.snr_db;
      return p;
    }
  }
  return {};
}

std::vector<StationPlot> SyntheticRadar::poll(double t_now) {
  std::vector<StationPlot> out;
  double dt = 0.05;
  if (last_t_ > 0.0) {
    dt = std::max(0.0, std::min(0.25, t_now - last_t_));
  }
  last_t_ = t_now;
  for (auto& t : truths_) {
    t.s = cuas::cv_predict(t.s, dt);
    // Keep the hostile UAS inside the rural SITE ring so lead intercept stays
    // kinematically feasible (no urban overflight). Reverse when outbound.
    if (t.id == kDroneId) {
      const double r = std::hypot(t.s.p.x(), t.s.p.y());
      constexpr double kKeepInM = 900.0;
      if (r > kKeepInM) {
        const double vr = (t.s.p.x() * t.s.v.x() + t.s.p.y() * t.s.v.y()) / std::max(r, 1.0);
        if (vr > 0.0) {
          t.s.v.x() = -t.s.v.x();
          t.s.v.y() = -t.s.v.y();
        }
      }
    }
    if (t.drop) {
      continue;
    }
    ++t.seq;
    StationPlot p;
    p.track_id = t.id;
    p.t_valid_s = t_now - 0.04;
    p.state = cuas::cv_predict(t.s, -0.04);
    p.covariance = cuas::Mat6::Identity();
    p.class_hint = t.cls;
    p.quality = cuas::TrackQuality::Confirmed;
    p.snr_db = t.snr_db;
    p.age_since_plot_s = 0.05f;
    p.plot_seq = t.seq;
    out.push_back(p);
  }
  return out;
}

std::vector<StationPlot> AsterixDecoder::decode(const uint8_t* data, size_t n) {
  last_error_.clear();
  if (!data || n < 3) {
    last_error_ = "truncated ASTERIX header";
    return {};
  }
  const uint8_t cat = data[0];
  if (cat == kAsterixCatLab) {
    if (n != sizeof(LabPlotDatagram)) {
      last_error_ = "lab CAT length mismatch";
      return {};
    }
    LabPlotDatagram rec{};
    std::memcpy(&rec, data, sizeof(rec));
    StationPlot p;
    p.track_id = rec.track_id;
    p.t_valid_s = static_cast<double>(rec.t_valid_ns) * 1e-9;
    p.state.p = {rec.p_ned[0], rec.p_ned[1], rec.p_ned[2]};
    p.state.v = {rec.v_ned[0], rec.v_ned[1], rec.v_ned[2]};
    p.class_hint = static_cast<cuas::Classification>(rec.classification);
    p.quality = static_cast<cuas::TrackQuality>(rec.quality);
    p.snr_db = rec.snr_db;
    p.covariance = cuas::Mat6::Identity();
    return {p};
  }

  std::vector<RadarPlot> plots;
  if (!ingest_bytes(data, n, &plots) || plots.empty()) {
    last_error_ = "ASTERIX/JSON decode produced no plots";
    return {};
  }
  std::vector<StationPlot> out;
  out.reserve(plots.size());
  for (auto& rp : plots) {
    if (!resolve_position(&rp)) {
      continue;
    }
    out.push_back(station_from_radar(rp));
  }
  if (out.empty()) {
    last_error_ = "plots had no usable position";
  }
  return out;
}

AsterixUdpStub::AsterixUdpStub(uint16_t bind_port) {
  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) {
    return;
  }
  const int yes = 1;
  ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  const int flags = ::fcntl(fd_, F_GETFL, 0);
  ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(bind_port);
  if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

AsterixUdpStub::~AsterixUdpStub() {
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

uint16_t AsterixUdpStub::bound_port() const {
  if (fd_ < 0) {
    return 0;
  }
  sockaddr_in addr{};
  socklen_t len = sizeof(addr);
  if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) < 0) {
    return 0;
  }
  return ntohs(addr.sin_port);
}

std::vector<StationPlot> AsterixUdpStub::inject(const uint8_t* data, size_t n, double t_now) {
  auto plots = decoder_.decode(data, n);
  if (t_now > 0.0) {
    for (auto& p : plots) {
      if (p.t_valid_s <= 0.0) {
        p.t_valid_s = t_now;
      }
    }
  }
  return plots;
}

UdpRadarSource::UdpRadarSource(uint16_t bind_port) : inner_(bind_port) {}

UdpRadarSource::~UdpRadarSource() = default;

std::vector<StationPlot> UdpRadarSource::poll(double t_now) { return inner_.poll(t_now); }

std::vector<StationPlot> AsterixUdpStub::poll(double /*t_now*/) {
  if (fd_ < 0) {
    return {};
  }
  std::vector<StationPlot> all;
  for (int k = 0; k < 32; ++k) {
    uint8_t buf[2048];
    sockaddr_in from{};
    socklen_t fromlen = sizeof(from);
    const ssize_t n =
        ::recvfrom(fd_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&from), &fromlen);
    if (n <= 0) {
      break;
    }
    auto plots = decoder_.decode(buf, static_cast<size_t>(n));
    all.insert(all.end(), plots.begin(), plots.end());
  }
  return all;
}

}  // namespace cuas_ground
