#pragma once

#include "cuas_core/types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace cuas_radio {

/// Packed RF datagram for the 10 km hop. Not DDS. Same fields as TrackUpdate.
/// Wire is little-endian packed CDR-style; protobuf schema is the long-term ICD twin.
inline constexpr uint32_t kMagic = 0x43554153;  // 'CUAS'
inline constexpr uint16_t kVersion = 1;
inline constexpr uint16_t kUdpPort = 45200;

#pragma pack(push, 1)
struct PackedTrackUpdate {
  uint32_t magic = kMagic;
  uint16_t version = kVersion;
  uint16_t flags = 0;
  uint64_t track_id = 0;
  uint32_t seq = 0;
  int64_t t_valid_ns = 0;
  int64_t t_sent_ns = 0;
  float p_ned[3]{};
  float v_ned[3]{};
  float a_ned[3]{};
  uint8_t accel_valid = 0;
  uint8_t quality = 0;
  uint8_t classification = 1;
  uint8_t time_sync_quality = 0;
  float snr_db = 0.f;
  float age_since_plot_s = 0.f;
  float cov_diag[6]{1, 1, 1, 1, 1, 1};
};
#pragma pack(pop)

inline constexpr std::size_t kPackedTrackBytes = sizeof(PackedTrackUpdate);  // 108

inline int64_t s_to_ns(double s) {
  if (!std::isfinite(s) || s <= 0.0) {
    return 0;
  }
  return static_cast<int64_t>(s * 1e9);
}

inline double ns_to_s(int64_t ns) { return static_cast<double>(ns) * 1e-9; }

inline constexpr uint16_t kFlagEngageAuthorized = 1u << 0;

inline PackedTrackUpdate pack(const cuas::TrackUpdate& u) {
  PackedTrackUpdate p;
  p.track_id = u.track_id;
  p.seq = u.seq;
  p.flags = u.engage_authorized ? kFlagEngageAuthorized : 0;
  p.t_valid_ns = s_to_ns(u.t_valid_s);
  p.t_sent_ns = s_to_ns(u.t_sent_s);
  p.p_ned[0] = static_cast<float>(u.state.p.x());
  p.p_ned[1] = static_cast<float>(u.state.p.y());
  p.p_ned[2] = static_cast<float>(u.state.p.z());
  p.v_ned[0] = static_cast<float>(u.state.v.x());
  p.v_ned[1] = static_cast<float>(u.state.v.y());
  p.v_ned[2] = static_cast<float>(u.state.v.z());
  p.a_ned[0] = static_cast<float>(u.state.a.x());
  p.a_ned[1] = static_cast<float>(u.state.a.y());
  p.a_ned[2] = static_cast<float>(u.state.a.z());
  p.accel_valid = u.state.accel_valid ? 1 : 0;
  p.quality = static_cast<uint8_t>(u.quality);
  p.classification = static_cast<uint8_t>(u.classification);
  p.time_sync_quality = static_cast<uint8_t>(u.time_sync_quality);
  p.snr_db = u.snr_db;
  p.age_since_plot_s = u.age_since_plot_s;
  for (int i = 0; i < 6; ++i) {
    p.cov_diag[i] = static_cast<float>(u.covariance(i, i));
  }
  return p;
}

/// Latest-wins on the RF hop: accept a newer seq, including unsigned wrap.
inline bool latest_wins(uint32_t last_seq, uint32_t seq) {
  return static_cast<int32_t>(seq - last_seq) > 0;
}

inline bool unpack(const PackedTrackUpdate& p, cuas::TrackUpdate* u) {
  if (!u || p.magic != kMagic || p.version != kVersion) {
    return false;
  }
  u->track_id = p.track_id;
  u->seq = p.seq;
  u->t_valid_s = ns_to_s(p.t_valid_ns);
  u->t_sent_s = ns_to_s(p.t_sent_ns);
  u->state.p = {p.p_ned[0], p.p_ned[1], p.p_ned[2]};
  u->state.v = {p.v_ned[0], p.v_ned[1], p.v_ned[2]};
  u->state.a = {p.a_ned[0], p.a_ned[1], p.a_ned[2]};
  u->state.accel_valid = p.accel_valid != 0;
  u->quality = static_cast<cuas::TrackQuality>(p.quality);
  u->classification = static_cast<cuas::Classification>(p.classification);
  u->time_sync_quality = p.time_sync_quality;
  u->snr_db = p.snr_db;
  u->age_since_plot_s = p.age_since_plot_s;
  u->engage_authorized = (p.flags & kFlagEngageAuthorized) != 0;
  u->covariance = cuas::Mat6::Identity();
  for (int i = 0; i < 6; ++i) {
    u->covariance(i, i) = std::max(1e-4, static_cast<double>(p.cov_diag[i]));
  }
  return true;
}

inline bool unpack_bytes(const uint8_t* data, size_t n, cuas::TrackUpdate* u) {
  if (!data || n != sizeof(PackedTrackUpdate)) {
    return false;
  }
  PackedTrackUpdate p;
  std::memcpy(&p, data, sizeof(p));
  return unpack(p, u);
}

}  // namespace cuas_radio
