#pragma once

#include "cuas_ground/radar_plot.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace cuas_ground {

/// ASTERIX CAT 048 (monoradar target reports) and CAT 062 (system tracks) stub.
/// Subset only — enough to land plots/tracks as RadarPlot. Not a full EUROCONTROL codec.
/// Wire is big-endian. Multiple records per datagram are accepted.

inline constexpr uint8_t kCat048 = 48;
inline constexpr uint8_t kCat062 = 62;

struct AsterixDecodeStats {
  int records = 0;
  int plots = 0;
  int rejected = 0;
};

/// Encode one CAT 048 plot: I048/010,140,020,040,161,110,120 (polar + 3D height + Doppler).
std::vector<uint8_t> encode_cat048(const RadarPlot& plot);

/// Encode one CAT 062 track: I062/010,070,100,185,040,080,130,220 (Cartesian NED).
std::vector<uint8_t> encode_cat062(const RadarPlot& plot);

/// Decode zero or more CAT 048/062 records. Truncated / unknown CAT → false if *no* plot decoded.
bool decode_asterix(const uint8_t* data, size_t n, std::vector<RadarPlot>* out,
                    AsterixDecodeStats* stats = nullptr);

inline bool decode_asterix(const std::vector<uint8_t>& bytes, std::vector<RadarPlot>* out,
                           AsterixDecodeStats* stats = nullptr) {
  return decode_asterix(bytes.data(), bytes.size(), out, stats);
}

}  // namespace cuas_ground
