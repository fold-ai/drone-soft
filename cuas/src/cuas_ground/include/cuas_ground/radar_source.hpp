#pragma once

// Ground radar ingest. SIL is synthetic plots at 20 Hz.
// Live: ASTERIX CAT-048/062 or JSON plots on UDP (see radar_ingest.hpp).

#include "cuas_core/types.hpp"
#include "cuas_ground/radar_plot.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace cuas_ground {

/// Operator-station plot (synthetic / lab CAT). Live ASTERIX uses radar_plot.hpp.
struct StationPlot {
  uint64_t track_id = 0;
  double t_valid_s = 0.0;
  cuas::KinematicState state;
  cuas::Mat6 covariance = cuas::Mat6::Identity();
  cuas::Classification class_hint = cuas::Classification::Unknown;
  cuas::TrackQuality quality = cuas::TrackQuality::Confirmed;
  float snr_db = 0.f;
  float age_since_plot_s = 0.f;
  uint32_t plot_seq = 0;
  uint8_t sac = 0;
  uint8_t sic = 0;
};

class RadarSource {
 public:
  virtual ~RadarSource() = default;
  virtual std::vector<StationPlot> poll(double t_now) = 0;
  virtual const char* name() const = 0;
  virtual void set_dropout(uint64_t /*track_id*/, bool /*drop*/) {}
};

/// Three rural-site tracks: drone (engage candidate), bird (no-fire), person (inhibit).
class SyntheticRadar final : public RadarSource {
 public:
  struct Config {
    double drone_n = 80.0;
    double drone_e = 2.0;
    double drone_d = -20.0;
    double drone_vn = -12.0;
    double drone_ve = 0.0;
    double drone_vd = 0.0;
    double bird_n = 60.0;
    double bird_e = 40.0;
    double bird_d = -15.0;
    double bird_vn = 2.0;
    double bird_ve = 8.0;
    double bird_vd = 0.0;
  };

  SyntheticRadar();
  explicit SyntheticRadar(Config cfg);
  std::vector<StationPlot> poll(double t_now) override;
  const char* name() const override { return "synthetic"; }

  void set_dropout(uint64_t track_id, bool drop) override;
  StationPlot truth(uint64_t track_id) const;

  /// SIL radio hole: mute TrackUpdate after `dropout_after_s` until `restore_after_s`.
  /// Restore is ignored unless it is strictly later than dropout. `dropout_after_s <= 0` = off.
  static bool sil_radio_dropout(double elapsed_s, double dropout_after_s, double restore_after_s);

  static constexpr uint64_t kDroneId = 42;
  static constexpr uint64_t kBirdId = 7;
  static constexpr uint64_t kPersonId = 99;

 private:
  struct Truth {
    uint64_t id = 0;
    cuas::KinematicState s;
    cuas::Classification cls = cuas::Classification::Unknown;
    float snr_db = 18.f;
    bool drop = false;
    uint32_t seq = 0;
  };
  std::vector<Truth> truths_;
  double last_t_ = -1.0;
};

/// ASTERIX CAT numbers. Lab category is first-party SIL injection, not EUROCONTROL.
inline constexpr uint8_t kAsterixCat048 = 48;
inline constexpr uint8_t kAsterixCat062 = 62;
inline constexpr uint8_t kAsterixCatLab = 0xC1;

#pragma pack(push, 1)
struct LabPlotDatagram {
  uint8_t category = kAsterixCatLab;
  uint16_t length = 0;
  uint64_t track_id = 0;
  int64_t t_valid_ns = 0;
  float p_ned[3]{};
  float v_ned[3]{};
  uint8_t classification = 0;
  uint8_t quality = 0;
  float snr_db = 0.f;
};
#pragma pack(pop)

inline LabPlotDatagram pack_lab_plot(const StationPlot& p) {
  LabPlotDatagram r;
  r.category = kAsterixCatLab;
  r.length = static_cast<uint16_t>(sizeof(LabPlotDatagram));
  r.track_id = p.track_id;
  r.t_valid_ns = static_cast<int64_t>(p.t_valid_s * 1e9);
  r.p_ned[0] = static_cast<float>(p.state.p.x());
  r.p_ned[1] = static_cast<float>(p.state.p.y());
  r.p_ned[2] = static_cast<float>(p.state.p.z());
  r.v_ned[0] = static_cast<float>(p.state.v.x());
  r.v_ned[1] = static_cast<float>(p.state.v.y());
  r.v_ned[2] = static_cast<float>(p.state.v.z());
  r.classification = static_cast<uint8_t>(p.class_hint);
  r.quality = static_cast<uint8_t>(p.quality);
  r.snr_db = p.snr_db;
  return r;
}

class AsterixDecoder {
 public:
  std::vector<StationPlot> decode(const uint8_t* data, size_t n);
  const std::string& last_error() const { return last_error_; }

 private:
  std::string last_error_;
};

/// UDP listener for ASTERIX CAT-048/062, lab CAT, or JSON plots.
class AsterixUdpStub final : public RadarSource {
 public:
  explicit AsterixUdpStub(uint16_t bind_port = 8600);
  ~AsterixUdpStub() override;
  std::vector<StationPlot> poll(double t_now) override;
  const char* name() const override { return "udp"; }
  const std::string& last_error() const { return decoder_.last_error(); }
  bool ok() const { return fd_ >= 0; }
  uint16_t bound_port() const;

  /// Inject a datagram without a socket (unit tests).
  std::vector<StationPlot> inject(const uint8_t* data, size_t n, double t_now = 0.0);

 private:
  int fd_ = -1;
  AsterixDecoder decoder_;
};

/// Configurable live source: JSON or CAT 048/062 datagrams on `radar_udp_port`.
class UdpRadarSource final : public RadarSource {
 public:
  explicit UdpRadarSource(uint16_t bind_port = kAsterixUdpPort);
  ~UdpRadarSource() override;
  std::vector<StationPlot> poll(double t_now) override;
  const char* name() const override { return "udp"; }

 private:
  AsterixUdpStub inner_;
};

}  // namespace cuas_ground
