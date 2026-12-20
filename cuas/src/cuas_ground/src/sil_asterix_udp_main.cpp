// Standalone SIL emitter: noisy UAS/bird/person CAT 048/062 (or JSON) to UDP.
// Pair with ground_node ingest_mode:=udp radar_udp_port:=45210
//   sil_asterix_udp --port 45210 --cat 62 --bird
// NET/INERT lab tool. No EMP/HPM.

#include "cuas_ground/sil_asterix.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

namespace {

void usage() {
  std::cerr << "usage: sil_asterix_udp [--port 45210] [--cat 48|62|json] [--bird] [--no-person]\n";
}

}  // namespace

int main(int argc, char** argv) {
  cuas_ground::SilUdpRadarSource::Config cfg;
  cfg.bind_port = 0;
  cfg.inject_bird = false;
  cfg.inject_person = true;
  uint16_t dest_port = cuas_ground::kAsterixUdpPort;
  for (int i = 1; i < argc; ++i) {
    const char* a = argv[i];
    if (std::strcmp(a, "--help") == 0 || std::strcmp(a, "-h") == 0) {
      usage();
      return 0;
    }
    if (std::strcmp(a, "--port") == 0 && i + 1 < argc) {
      dest_port = static_cast<uint16_t>(std::stoi(argv[++i]));
    } else if (std::strcmp(a, "--cat") == 0 && i + 1 < argc) {
      cfg.wire = cuas_ground::sil_wire_from_name(argv[++i]);
    } else if (std::strcmp(a, "--bird") == 0) {
      cfg.inject_bird = true;
    } else if (std::strcmp(a, "--no-person") == 0) {
      cfg.inject_person = false;
    } else {
      usage();
      return 2;
    }
  }

  cuas_ground::SilUdpRadarSource src(cfg);
  const int tx = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (tx < 0) {
    std::cerr << "sil_asterix_udp: tx socket failed\n";
    return 1;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(dest_port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  using clock = std::chrono::steady_clock;
  const auto dt = std::chrono::milliseconds(50);
  auto t0 = clock::now();
  double t_s = 1.0;
  std::cerr << "sil_asterix_udp → 127.0.0.1:" << dest_port << " wire="
            << static_cast<int>(cfg.wire) << " (NET/INERT)\n";
  for (;;) {
    auto bytes = src.encode_scan(t_s);
    if (!bytes.empty()) {
      ::sendto(tx, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    }
    t_s += 0.05;
    t0 += dt;
    std::this_thread::sleep_until(t0);
  }
}
