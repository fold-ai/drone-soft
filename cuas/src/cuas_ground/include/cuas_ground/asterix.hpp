#pragma once

#include "cuas_ground/radar_plot.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace cuas_ground {

/// ASTERIX CAT 048 (monoradar target reports) and CAT 062 (system tracks).
/// EUROCONTROL UAP subset (CAT 048 ed. 1.21 / CAT 062 ed. 1.18 FRNs we need for
/// C-UAS SIL + vendor stand-in). Unknown / extra FRNs are skipped, not a full codec.
/// Wire is big-endian. Multiple records per datagram are accepted (incl. CAT 034/065 skip).

inline constexpr uint8_t kCat034 = 34;
inline constexpr uint8_t kCat048 = 48;
inline constexpr uint8_t kCat062 = 62;
inline constexpr uint8_t kCat065 = 65;

struct AsterixDecodeStats {
  int records = 0;
  int plots = 0;
  int rejected = 0;
};

/// Encode one CAT 048 plot: I048/010,140,020,040,130,161,042,200,170,110,120.
std::vector<uint8_t> encode_cat048(const RadarPlot& plot);

/// Encode one CAT 062 track: I062/010,070,100,185,040,080,130,136,220 (Cartesian NED).
std::vector<uint8_t> encode_cat062(const RadarPlot& plot);

/// Concatenate already-framed ASTERIX records into one datagram.
std::vector<uint8_t> concat_asterix(const std::vector<std::vector<uint8_t>>& records);

/// Decode zero or more CAT 048/062 records. Other categories are skipped by declared length.
/// Truncated / unusable → false if *no* plot decoded.
bool decode_asterix(const uint8_t* data, size_t n, std::vector<RadarPlot>* out,
                    AsterixDecodeStats* stats = nullptr);

inline bool decode_asterix(const std::vector<uint8_t>& bytes, std::vector<RadarPlot>* out,
                           AsterixDecodeStats* stats = nullptr) {
  return decode_asterix(bytes.data(), bytes.size(), out, stats);
}

}  // namespace cuas_ground
