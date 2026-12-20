#pragma once

/// Packed RF datagrams besides TrackUpdate. ROS 2 / DDS stays on the LAN.

#include "cuas_core/types.hpp"

#include <cstdint>
#include <cstring>

namespace cuas_radio {

inline constexpr uint32_t kMagicOp = 0x43554F50;    // 'CUOP'
inline constexpr uint32_t kMagicDownlink = 0x4355444C;  // 'CUDL'
inline constexpr uint16_t kPackedVersion = 1;

#pragma pack(push, 1)
struct PackedOperatorCommand {
  uint32_t magic = kMagicOp;
  uint16_t version = kPackedVersion;
  uint8_t command = 0;  // 3 abort, 4 inhibit, 5 clear, 6 fire, 7 watchdog, 8 RTB
  uint8_t reserved = 0;
  uint64_t track_id = 0;
  uint32_t seq = 0;
};

struct PackedDownlink {
  uint32_t magic = kMagicDownlink;
  uint16_t version = kPackedVersion;
  uint8_t mode = 0;
  uint8_t locked = 0;
  uint64_t track_id = 0;
  float lock_quality = 0.f;
  float az_rad = 0.f;
  float el_rad = 0.f;
  uint8_t classification = 0;
  uint8_t fire_ok = 0;
  uint8_t confirm_hits = 0;
  uint8_t reserved = 0;
};
#pragma pack(pop)

inline bool unpack_op(const PackedOperatorCommand& p, uint8_t* command, uint64_t* track_id) {
  if (p.magic != kMagicOp || p.version != kPackedVersion) {
    return false;
  }
  if (command) {
    *command = p.command;
  }
  if (track_id) {
    *track_id = p.track_id;
  }
  return true;
}

inline bool unpack_downlink(const PackedDownlink& p) {
  return p.magic == kMagicDownlink && p.version == kPackedVersion;
}

inline uint32_t peek_magic(const uint8_t* data, size_t n) {
  if (!data || n < 4) {
    return 0;
  }
  uint32_t m = 0;
  std::memcpy(&m, data, 4);
  return m;
}

}  // namespace cuas_radio
