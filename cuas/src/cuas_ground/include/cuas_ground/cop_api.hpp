#pragma once

// COP JSON + HITL HTTP dispatch used by ground_node :8090 and host tests.
// WebSocket `/ws` pushes the same snapshot the GET `/api/status` body uses.

#include "cuas_core/types.hpp"
#include "cuas_ground/station.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace cuas_ground {

struct CopLive {
  uint8_t air_mode = 0;
  std::string air_mode_name{"IDLE"};
  float lock_quality = 0.f;
  bool seeker_locked = false;
  uint64_t seeker_track_id = 0;
  float seeker_az_rad = 0.f;
  float seeker_el_rad = 0.f;
  bool effector_arm = false;
  bool fire_ok = false;
  bool ownship_valid = false;
  double own_n = 0.0;
  double own_e = 0.0;
  double own_d = -2.0;
  double own_vn = 0.0;
  double own_ve = 0.0;
  double own_vd = 0.0;
  double own_yaw = 0.0;
  double site_lat = 41.3915;
  double site_lon = -74.6872;
  double site_ring_m = 2000.0;
  std::string site_name{"SITE-1"};
  uint8_t canister_phase = 0;
  std::string canister_phase_name{"STOWED"};
  bool canister_gps_ok = false;
  bool canister_att_ok = false;
  bool canister_hatch_open = false;
  bool canister_airborne = false;
  std::string canister_reason;
};

struct FireDecision {
  bool accepted = false;
  std::string reason;
};

/// FIRE: designation + dead-man + arm + UAS + seeker lock + no people/bird/abort.
FireDecision evaluate_fire(const GroundStation& st, const CopLive& live);

std::string json_escape(std::string_view s);
std::string encode_cop_json(const GroundStation& st, const CopLive& live);

struct CopRequest {
  std::string method;
  std::string path;
  std::string body;
  std::string ws_key;
  bool wants_ws = false;
};

bool parse_http_request(std::string_view raw, CopRequest* out);

struct CopReply {
  int code = 200;
  std::string body;
  std::string extra_headers;
  bool keep_ws = false;
};

/// Mutates station on POST designate/arm/abort/fire/deadman/inhibit/classify/rtb/reset.
CopReply dispatch_cop(GroundStation& st, CopLive* live, const CopRequest& req);

std::string http_response(const CopReply& r);
std::string ws_handshake_response(std::string_view key);
std::string ws_text_frame(std::string_view payload);
std::string ws_accept_key(std::string_view key);

}  // namespace cuas_ground
