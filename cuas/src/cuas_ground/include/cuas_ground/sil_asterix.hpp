#pragma once

// UDP SIL: noisy 1–3 m UAS vs bird vs person encoded as CAT 048/062 (or JSON)
// and looped through the same UDP ingest path as a live mast.

#include "cuas_ground/asterix.hpp"
#include "cuas_ground/radar_source.hpp"
#include "cuas_ground/sil_radar.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace cuas_ground {

enum class SilWire : uint8_t { Json = 0, Cat048 = 48, Cat062 = 62 };

SilWire sil_wire_from_name(std::string_view name);

/// Encode one SIL scan as a single datagram (concatenated ASTERIX records or a JSON array).
std::vector<uint8_t> encode_sil_datagram(const std::vector<RadarPlot>& plots, SilWire wire);

/// Map SIL track numbers onto class when the wire (CAT 048/062) has no UAS/bird field.
void apply_sil_class_hint(RadarPlot* plot);

/// In-process UDP SIL: SilRadar noise → CAT 048/062/JSON → localhost UDP → AsterixUdpStub.
class SilUdpRadarSource final : public RadarSource {
 public:
  struct Config {
    uint16_t bind_port = kAsterixUdpPort;
    SilWire wire = SilWire::Cat062;
    bool inject_bird = true;
    bool inject_person = true;
    double uas_sigma_m = kUasSigmaDefaultM;
    uint32_t seed = 1;
    SyntheticRadar::Config truth;
  };

  SilUdpRadarSource();
  explicit SilUdpRadarSource(Config cfg);
  ~SilUdpRadarSource() override;

  std::vector<StationPlot> poll(double t_now) override;
  const char* name() const override { return "sil_radar"; }
  void set_dropout(uint64_t track_id, bool drop) override;

  bool ok() const { return rx_.ok() && tx_fd_ >= 0; }
  uint16_t bound_port() const { return rx_.bound_port(); }
  SilWire wire() const { return cfg_.wire; }

  /// Sample noisy plots and encode a datagram (does not send).
  std::vector<uint8_t> encode_scan(double t_now);
  /// Encode+send the current truth scan to the bound UDP port.
  std::vector<uint8_t> emit_scan(double t_now);

 private:
  std::vector<RadarPlot> sample_scan(double t_now);
  bool send_bytes(const std::vector<uint8_t>& bytes);

  Config cfg_;
  SyntheticRadar truth_;
  SilRadar sil_;
  AsterixUdpStub rx_;
  int tx_fd_ = -1;
};

}  // namespace cuas_ground
