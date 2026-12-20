#pragma once

/// Virtual UART for the SIL inhibit MCU: Unix-domain stream socket, packed frames.
/// Corrupt / truncated / wrong-magic frames are fail-closed (ENABLE low).
/// This is not a live EM weapon interface.

#include "cuas_core/mcu_inhibit.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace cuas {

inline constexpr uint32_t kMcuMagic = 0x43554D43;  // 'CUMC'
inline constexpr uint16_t kMcuVersion = 1;

#pragma pack(push, 1)
struct PackedMcuStatus {
  uint32_t magic = kMcuMagic;
  uint16_t version = kMcuVersion;
  uint32_t seq = 0;
  uint8_t enable = 0;
  uint8_t inhibit_people = 0;
  uint8_t inhibit_ground = 0;
  uint8_t abort = 0;
  uint8_t reason_bits = 0;
  uint8_t checksum = 0;
};
#pragma pack(pop)

inline uint8_t mcu_checksum(const PackedMcuStatus& f) {
  PackedMcuStatus tmp = f;
  tmp.checksum = 0;
  const auto* p = reinterpret_cast<const uint8_t*>(&tmp);
  uint8_t c = 0;
  for (size_t i = 0; i < sizeof(PackedMcuStatus); ++i) {
    c ^= p[i];
  }
  return c;
}

inline PackedMcuStatus pack_mcu_status(uint32_t seq, const McuInhibitOutput& o) {
  PackedMcuStatus f;
  f.seq = seq;
  f.enable = o.enable ? 1 : 0;
  f.inhibit_people = o.inhibit_people ? 1 : 0;
  f.inhibit_ground = o.inhibit_ground ? 1 : 0;
  f.abort = o.abort ? 1 : 0;
  f.reason_bits = o.reason_bits;
  f.checksum = mcu_checksum(f);
  return f;
}

inline bool unpack_mcu_status(const uint8_t* data, size_t n, PackedMcuStatus* out) {
  if (!data || !out || n != sizeof(PackedMcuStatus)) {
    return false;
  }
  PackedMcuStatus f;
  std::memcpy(&f, data, sizeof(f));
  if (f.magic != kMcuMagic || f.version != kMcuVersion) {
    return false;
  }
  const uint8_t got = f.checksum;
  if (got != mcu_checksum(f)) {
    return false;
  }
  *out = f;
  return true;
}

inline bool unpack_mcu_status(const PackedMcuStatus& f, PackedMcuStatus* out) {
  return unpack_mcu_status(reinterpret_cast<const uint8_t*>(&f), sizeof(f), out);
}

/// MCU side: bind/listen, accept one client, write status frames.
class McuInhibitSocketServer {
 public:
  McuInhibitSocketServer() = default;
  McuInhibitSocketServer(const McuInhibitSocketServer&) = delete;
  McuInhibitSocketServer& operator=(const McuInhibitSocketServer&) = delete;
  ~McuInhibitSocketServer() { close(); }

  bool listen(const std::string& path);
  void close();
  void accept_pending();
  bool client_connected() const { return client_fd_ >= 0; }
  bool send_status(const PackedMcuStatus& st);
  const std::string& path() const { return path_; }

 private:
  int listen_fd_ = -1;
  int client_fd_ = -1;
  std::string path_;
};

/// payload_proxy side: connect, drain latest frame, fail-closed if stale/gone.
class McuInhibitSocketClient {
 public:
  McuInhibitSocketClient() = default;
  McuInhibitSocketClient(const McuInhibitSocketClient&) = delete;
  McuInhibitSocketClient& operator=(const McuInhibitSocketClient&) = delete;
  ~McuInhibitSocketClient() { close(); }

  bool connect(const std::string& path);
  void close();
  bool connected() const { return fd_ >= 0; }
  /// Non-blocking drain. Returns true if at least one valid frame was stored.
  bool recv_latest();
  /// Fail-closed view: ENABLE is high only with a valid frame inside watchdog_s.
  McuInhibitOutput poll(double now_s, double watchdog_s);

 private:
  int fd_ = -1;
  PackedMcuStatus last_{};
  bool have_frame_ = false;
  double last_t_s_ = -1.0;
  uint8_t partial_[sizeof(PackedMcuStatus)]{};
  size_t partial_n_ = 0;
  uint8_t last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
};

std::string unique_mcu_socket_path();

}  // namespace cuas
