#include "cuas_ground/cop_api.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_ground/classification.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <vector>

namespace cuas_ground {
namespace {

uint64_t json_u64(const std::string& b, const char* key, uint64_t def) {
  const std::string pat = std::string("\"") + key + "\"";
  const auto i = b.find(pat);
  if (i == std::string::npos) {
    return def;
  }
  const auto c = b.find(':', i);
  if (c == std::string::npos) {
    return def;
  }
  return static_cast<uint64_t>(std::strtoull(b.c_str() + c + 1, nullptr, 10));
}

bool json_bool(const std::string& b, const char* key, bool def) {
  const std::string pat = std::string("\"") + key + "\"";
  const auto i = b.find(pat);
  if (i == std::string::npos) {
    return def;
  }
  const auto c = b.find(':', i);
  if (c == std::string::npos) {
    return def;
  }
  if (b.find("true", c) < b.find("false", c) && b.find("true", c) < c + 16) {
    return true;
  }
  if (b.find("false", c) < c + 16) {
    return false;
  }
  return def;
}

std::string json_str(const std::string& b, const char* key) {
  const std::string pat = std::string("\"") + key + "\"";
  const auto i = b.find(pat);
  if (i == std::string::npos) {
    return {};
  }
  const auto q1 = b.find('"', b.find(':', i) + 1);
  if (q1 == std::string::npos) {
    return {};
  }
  const auto q2 = b.find('"', q1 + 1);
  if (q2 == std::string::npos) {
    return {};
  }
  return b.substr(q1 + 1, q2 - q1 - 1);
}

cuas::Classification class_from_json(const std::string& body, uint8_t fallback) {
  const auto name = json_str(body, "classification");
  cuas::Classification c{};
  if (!name.empty() && parse_operator_class(name, &c)) {
    return c;
  }
  const auto n = json_u64(body, "classification", fallback);
  return static_cast<cuas::Classification>(n);
}

const char* quality_name(cuas::TrackQuality q) {
  switch (q) {
    case cuas::TrackQuality::Confirmed:
      return "confirmed";
    case cuas::TrackQuality::Coasting:
      return "coasting";
    case cuas::TrackQuality::Lost:
      return "lost";
  }
  return "confirmed";
}

std::string json_ok(bool ok, const std::string& reason) {
  return std::string("{\"accepted\":") + (ok ? "true" : "false") + ",\"ok\":" +
         (ok ? "true" : "false") + ",\"reason\":\"" + json_escape(reason) + "\"}";
}

// SHA-1 (RFC 3174) for the WebSocket accept key only.
void sha1(const uint8_t* data, size_t n, uint8_t out[20]) {
  uint32_t h0 = 0x67452301u, h1 = 0xEFCDAB89u, h2 = 0x98BADCFEu, h3 = 0x10325476u,
           h4 = 0xC3D2E1F0u;
  auto rol = [](uint32_t v, int b) { return (v << b) | (v >> (32 - b)); };
  std::vector<uint8_t> buf(data, data + n);
  const uint64_t bits = static_cast<uint64_t>(n) * 8ull;
  buf.push_back(0x80);
  while ((buf.size() % 64) != 56) {
    buf.push_back(0);
  }
  for (int i = 7; i >= 0; --i) {
    buf.push_back(static_cast<uint8_t>((bits >> (i * 8)) & 0xff));
  }
  for (size_t off = 0; off < buf.size(); off += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<uint32_t>(buf[off + i * 4]) << 24) |
             (static_cast<uint32_t>(buf[off + i * 4 + 1]) << 16) |
             (static_cast<uint32_t>(buf[off + i * 4 + 2]) << 8) |
             static_cast<uint32_t>(buf[off + i * 4 + 3]);
    }
    for (int i = 16; i < 80; ++i) {
      w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
    for (int i = 0; i < 80; ++i) {
      uint32_t f, k;
      if (i < 20) {
        f = (b & c) | ((~b) & d);
        k = 0x5A827999u;
      } else if (i < 40) {
        f = b ^ c ^ d;
        k = 0x6ED9EBA1u;
      } else if (i < 60) {
        f = (b & c) | (b & d) | (c & d);
        k = 0x8F1BBCDCu;
      } else {
        f = b ^ c ^ d;
        k = 0xCA62C1D6u;
      }
      const uint32_t temp = rol(a, 5) + f + e + k + w[i];
      e = d;
      d = c;
      c = rol(b, 30);
      b = a;
      a = temp;
    }
    h0 += a;
    h1 += b;
    h2 += c;
    h3 += d;
    h4 += e;
  }
  const uint32_t hs[5] = {h0, h1, h2, h3, h4};
  for (int i = 0; i < 5; ++i) {
    out[i * 4] = static_cast<uint8_t>((hs[i] >> 24) & 0xff);
    out[i * 4 + 1] = static_cast<uint8_t>((hs[i] >> 16) & 0xff);
    out[i * 4 + 2] = static_cast<uint8_t>((hs[i] >> 8) & 0xff);
    out[i * 4 + 3] = static_cast<uint8_t>(hs[i] & 0xff);
  }
}

std::string b64(const uint8_t* data, size_t n) {
  static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string o;
  o.reserve(((n + 2) / 3) * 4);
  for (size_t i = 0; i < n; i += 3) {
    const uint32_t a = data[i];
    const uint32_t b = i + 1 < n ? data[i + 1] : 0;
    const uint32_t c = i + 2 < n ? data[i + 2] : 0;
    const uint32_t v = (a << 16) | (b << 8) | c;
    o.push_back(tbl[(v >> 18) & 63]);
    o.push_back(tbl[(v >> 12) & 63]);
    o.push_back(i + 1 < n ? tbl[(v >> 6) & 63] : '=');
    o.push_back(i + 2 < n ? tbl[v & 63] : '=');
  }
  return o;
}

}  // namespace

std::string json_escape(std::string_view s) {
  std::string o;
  o.reserve(s.size());
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o.push_back('\\');
    }
    if (static_cast<unsigned char>(c) < 0x20) {
      continue;
    }
    o.push_back(c);
  }
  return o;
}

cuas::InterceptSolution cop_lead_intercept(const GroundStation& st, const CopLive& live,
                                           uint64_t* track_id_out = nullptr) {
  const auto snap = st.snapshot();
  const OperatorTrack* tgt = nullptr;
  if (snap.designated) {
    tgt = st.track(snap.designated_track_id);
  }
  if (!tgt) {
    for (const auto& tr : snap.tracks) {
      const auto cls = tr.operator_class_set ? tr.operator_class : tr.plot.class_hint;
      if (cls == cuas::Classification::Uas) {
        tgt = &tr;
        break;
      }
    }
  }
  if (track_id_out) {
    *track_id_out = tgt ? tgt->plot.track_id : 0;
  }
  if (!tgt) {
    cuas::InterceptSolution o;
    o.reason = "no track";
    return o;
  }
  const cuas::Vec3 own_p = live.ownship_valid ? cuas::Vec3{live.own_n, live.own_e, live.own_d}
                                              : cuas::Vec3::Zero();
  cuas::InterceptBounds b;
  b.fence_radius_m = live.site_ring_m > 1.0 ? live.site_ring_m : 2000.0;
  return cuas::solve_lead_intercept(own_p, tgt->plot.state.p, tgt->plot.state.v, b);
}

static bool class_blocks_fire(cuas::Classification c, std::string* reason) {
  if (c == cuas::Classification::Person) {
    if (reason) {
      *reason = "person: inhibit_people, no-fire";
    }
    return true;
  }
  if (c == cuas::Classification::Bird) {
    if (reason) {
      *reason = "bird = no-fire";
    }
    return true;
  }
  if (c != cuas::Classification::Uas) {
    if (reason) {
      *reason = "only drone class may fire";
    }
    return true;
  }
  return false;
}

FireDecision evaluate_fire(const GroundStation& st, const CopLive& live) {
  FireDecision d;
  const auto snap = st.snapshot();
  if (snap.abort_latched) {
    d.reason = "abort latched";
    return d;
  }
  if (!snap.designated) {
    d.reason = "pre-launch TargetDesignation required";
    return d;
  }
  if (!snap.deadman_ok) {
    d.reason = "dead-man required";
    return d;
  }
  if (st.fire_blocked()) {
    d.reason = "fire inhibited";
    return d;
  }
  const auto* tgt = st.track(snap.designated_track_id);
  if (!tgt) {
    d.reason = "designated track not on list";
    return d;
  }
  if (class_blocks_fire(snap.operator_class, &d.reason) ||
      class_blocks_fire(tgt->operator_class, &d.reason) ||
      class_blocks_fire(tgt->plot.class_hint, &d.reason)) {
    return d;
  }
  if (snap.inhibit_people) {
    d.reason = "person: inhibit_people, no-fire";
    return d;
  }
  if (tgt->plot.quality == cuas::TrackQuality::Lost ||
      tgt->plot.quality == cuas::TrackQuality::Coasting) {
    d.reason = "do not fire on a coasting/lost track";
    return d;
  }
  if (!snap.engage_authorized) {
    d.reason = "engage_authorized required";
    return d;
  }
  if (!snap.arm_requested) {
    d.reason = "arm required before fire";
    return d;
  }
  if (!live.seeker_locked) {
    d.reason = "no lock";
    return d;
  }
  if (live.seeker_track_id != 0 && live.seeker_track_id != snap.designated_track_id) {
    d.reason = "seeker track mismatch";
    return d;
  }
  const auto lead = cop_lead_intercept(st, live);
  if (!lead.feasible) {
    d.reason = std::string("kinematic intercept infeasible: ") + (lead.reason ? lead.reason : "");
    return d;
  }
  d.accepted = true;
  d.reason = "fire (net/inert)";
  return d;
}

std::string encode_cop_json(const GroundStation& st, const CopLive& live) {
  const auto snap = st.snapshot();
  const auto fire = evaluate_fire(st, live);
  std::ostringstream js;
  js << "{\"designated\":" << (snap.designated ? "true" : "false")
     << ",\"track_id\":" << snap.designated_track_id
     << ",\"designation_seq\":" << snap.designation_seq
     << ",\"engage_authorized\":" << (snap.engage_authorized ? "true" : "false")
     << ",\"abort_latched\":" << (snap.abort_latched ? "true" : "false")
     << ",\"inhibit_people\":" << (snap.inhibit_people ? "true" : "false")
     << ",\"inhibit_ground\":" << (snap.inhibit_ground ? "true" : "false")
     << ",\"inhibit_latched\":" << (snap.inhibit_latched ? "true" : "false")
     << ",\"site_clear\":" << (snap.site_clear ? "true" : "false")
     << ",\"deadman_ok\":" << (snap.deadman_ok ? "true" : "false")
     << ",\"arm_requested\":" << (snap.arm_requested ? "true" : "false")
     << ",\"classification\":\"" << operator_class_name(snap.operator_class) << "\""
     << ",\"radar_source\":\"" << json_escape(snap.radar_source) << "\""
     << ",\"air_mode\":\"" << json_escape(live.air_mode_name) << "\""
     << ",\"air_mode_id\":" << static_cast<int>(live.air_mode)
     << ",\"lock_quality\":" << live.lock_quality
     << ",\"seeker_locked\":" << (live.seeker_locked ? "true" : "false")
     << ",\"seeker_track_id\":" << live.seeker_track_id
     << ",\"seeker_az_rad\":" << live.seeker_az_rad << ",\"seeker_el_rad\":" << live.seeker_el_rad
     << ",\"abort_note\":\"" << json_escape(snap.abort_note) << "\""
     << ",\"legal_banner\":\"NET/INERT — no EMP/HPM\""
     << ",\"canister\":{\"phase\":\"" << json_escape(live.canister_phase_name)
     << "\",\"phase_id\":" << static_cast<int>(live.canister_phase)
     << ",\"gps_ok\":" << (live.canister_gps_ok ? "true" : "false")
     << ",\"att_ok\":" << (live.canister_att_ok ? "true" : "false")
     << ",\"hatch_open\":" << (live.canister_hatch_open ? "true" : "false")
     << ",\"airborne\":" << (live.canister_airborne ? "true" : "false")
     << ",\"reason\":\"" << json_escape(live.canister_reason) << "\"}"
     << ",\"fire_ok\":" << (live.fire_ok && fire.accepted ? "true" : "false")
     << ",\"fire_blocked\":" << (fire.accepted ? "false" : "true")
     << ",\"fire_reason\":\"" << json_escape(fire.reason) << "\""
     << ",\"effector_arm\":" << (live.effector_arm ? "true" : "false")
     << ",\"rtb_latched\":" << (snap.rtb_latched ? "true" : "false")
     << ",\"site\":{\"lat\":" << live.site_lat << ",\"lon\":" << live.site_lon << ",\"name\":\""
     << json_escape(live.site_name) << "\",\"ring_m\":" << live.site_ring_m << "}"
     << ",\"ownship\":{\"valid\":" << (live.ownship_valid ? "true" : "false") << ",\"n\":" << live.own_n
     << ",\"e\":" << live.own_e << ",\"d\":" << live.own_d << ",\"vn\":" << live.own_vn
     << ",\"ve\":" << live.own_ve << ",\"vd\":" << live.own_vd << ",\"yaw\":" << live.own_yaw << "}";
  uint64_t pip_id = 0;
  const auto lead = cop_lead_intercept(st, live, &pip_id);
  const auto mode = static_cast<cuas::Mode>(live.air_mode);
  const char* phase = cuas::intercept_phase_name(mode, snap.kill_latched);
  const char* gnc = cuas::guidance_source_name(mode);
  js << ",\"intercept\":{\"phase\":\"" << phase << "\",\"track_id\":" << snap.designated_track_id
     << ",\"sil\":" << ((!live.seeker_locked && snap.kill_latched) ? "true" : "false")
     << ",\"guidance\":\"" << gnc << "\",\"reason\":\"" << json_escape(live.air_mode_name) << "\"}";
  js << ",\"intercept_point\":{\"feasible\":" << (lead.feasible ? "true" : "false")
     << ",\"n\":" << lead.intercept_ned.x() << ",\"e\":" << lead.intercept_ned.y()
     << ",\"d\":" << lead.intercept_ned.z() << ",\"t_go_s\":" << lead.t_go_s
     << ",\"interceptor_mps\":" << lead.interceptor_speed_mps
     << ",\"target_mps\":" << lead.target_speed_mps << ",\"track_id\":" << pip_id
     << ",\"reason\":\"" << json_escape(lead.reason ? lead.reason : "") << "\"}"
     << ",\"tracks\":[";
  bool first = true;
  for (const auto& tr : snap.tracks) {
    if (!first) {
      js << ",";
    }
    first = false;
    js << "{\"track_id\":" << tr.plot.track_id << ",\"class\":\""
       << operator_class_name(tr.operator_class) << "\",\"radar_class\":\""
       << operator_class_name(tr.plot.class_hint) << "\",\"snr_db\":" << tr.plot.snr_db
       << ",\"designated\":" << (tr.designated ? "true" : "false") << ",\"n\":" << tr.plot.state.p.x()
       << ",\"e\":" << tr.plot.state.p.y() << ",\"d\":" << tr.plot.state.p.z()
       << ",\"vn\":" << tr.plot.state.v.x() << ",\"ve\":" << tr.plot.state.v.y()
       << ",\"vd\":" << tr.plot.state.v.z() << ",\"quality\":\"" << quality_name(tr.plot.quality)
       << "\",\"age_s\":" << tr.plot.age_since_plot_s << "}";
  }
  const double e1n = live.ownship_valid ? live.own_n : 2.0;
  const double e1e = live.ownship_valid ? live.own_e : -8.0;
  const double e1d = live.ownship_valid ? live.own_d : -2.0;
  const double e1vn = live.ownship_valid ? live.own_vn : 0.0;
  const double e1ve = live.ownship_valid ? live.own_ve : 0.0;
  const double e1hdg = (std::abs(e1vn) < 1e-6 && std::abs(e1ve) < 1e-6)
                           ? 0.0
                           : std::atan2(e1ve, e1vn) * 180.0 / 3.141592653589793;
  const double e1spd = std::hypot(e1vn, e1ve) * 3.6;
  const char* e1st = snap.abort_latched ? (snap.rtb_latched ? "rtb" : "abort")
                                        : snap.arm_requested ? "enroute" : "standby";
  js << "],\"assets\":["
     << "{\"id\":\"eagle-1\",\"callsign\":\"EAGLE-1\",\"kind\":\"striker\",\"status\":\"" << e1st
     << "\",\"n\":" << e1n << ",\"e\":" << e1e << ",\"d\":" << e1d << ",\"heading\":" << e1hdg
     << ",\"speed_kmh\":" << e1spd << ",\"alt_m\":" << std::max(0.0, -e1d) << ",\"link_pct\":94"
     << (snap.designated ? ",\"assigned_track_id\":" + std::to_string(snap.designated_track_id) : "")
     << "},"
     << "{\"id\":\"eagle-2\",\"callsign\":\"EAGLE-2\",\"kind\":\"striker\",\"status\":\"standby\""
     << ",\"n\":-18,\"e\":12,\"d\":-2,\"heading\":40,\"speed_kmh\":0,\"alt_m\":2,\"link_pct\":91},"
     << "{\"id\":\"scout-1\",\"callsign\":\"SCOUT-1\",\"kind\":\"scout\",\"status\":\"overwatch\""
     << ",\"n\":28,\"e\":-24,\"d\":-160,\"heading\":200,\"speed_kmh\":55,\"alt_m\":160,\"link_pct\":86}"
     << "]}";
  return js.str();
}

bool parse_http_request(std::string_view raw, CopRequest* out) {
  if (!out || raw.empty()) {
    return false;
  }
  *out = {};
  const auto nl = raw.find("\r\n");
  const auto line = raw.substr(0, nl == std::string_view::npos ? raw.size() : nl);
  const auto sp = line.find(' ');
  if (sp == std::string_view::npos) {
    return false;
  }
  const auto sp2 = line.find(' ', sp + 1);
  out->method = std::string(line.substr(0, sp));
  out->path = std::string(line.substr(sp + 1, (sp2 == std::string_view::npos ? line.size() : sp2) - sp - 1));
  const auto q = out->path.find('?');
  if (q != std::string::npos) {
    out->path.resize(q);
  }
  const auto body_at = raw.find("\r\n\r\n");
  if (body_at != std::string_view::npos) {
    out->body = std::string(raw.substr(body_at + 4));
  }
  const auto up = raw.find("Upgrade:");
  const auto key = raw.find("Sec-WebSocket-Key:");
  if (up != std::string_view::npos && key != std::string_view::npos) {
    auto rest = raw.substr(key + 18);
    while (!rest.empty() && (rest.front() == ' ' || rest.front() == '\t')) {
      rest.remove_prefix(1);
    }
    const auto end = rest.find('\r');
    out->ws_key = std::string(rest.substr(0, end));
    out->wants_ws = !out->ws_key.empty();
  }
  return true;
}

CopReply dispatch_cop(GroundStation& st, CopLive* live, const CopRequest& req) {
  CopReply r;
  CopLive dummy;
  CopLive& L = live ? *live : dummy;
  if (req.method == "OPTIONS") {
    r.body = "{}";
    return r;
  }
  if (req.wants_ws || req.path == "/ws") {
    if (req.ws_key.empty()) {
      r.code = 400;
      r.body = json_ok(false, "websocket key required");
      return r;
    }
    r.code = 101;
    r.keep_ws = true;
    r.extra_headers = std::string("Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ") +
                      ws_accept_key(req.ws_key) + "\r\n";
    r.body.clear();
    return r;
  }

  const double t = st.last_tick_s() > 0.0 ? st.last_tick_s() : 1.0;
  if (req.method == "POST" && req.path == "/api/designate") {
    const auto id = json_u64(req.body, "track_id", 42);
    const auto cls = class_from_json(req.body, 1);
    const bool eng = json_bool(req.body, "engage_authorized", true);
    const auto d = st.designate(id, cls, eng, t);
    r.code = d.accepted ? 200 : 400;
    r.body = json_ok(d.accepted, d.reason);
    return r;
  }
  if (req.method == "POST" && req.path == "/api/arm") {
    const auto lead = cop_lead_intercept(st, L);
    if (!lead.feasible) {
      r.code = 400;
      r.body = json_ok(false, std::string("kinematic intercept infeasible: ") +
                                  (lead.reason ? lead.reason : ""));
      return r;
    }
    const auto id = json_u64(req.body, "track_id", 42);
    const auto d = st.request_arm(id);
    r.code = d.accepted ? 200 : 400;
    r.body = json_ok(d.accepted, d.reason);
    return r;
  }
  if (req.method == "POST" && req.path == "/api/abort") {
    const auto note = json_str(req.body, "note");
    st.abort(note.empty() ? "HITL abort" : note.c_str());
    r.body = json_ok(true, "aborted");
    return r;
  }
  if (req.method == "POST" && req.path == "/api/rtb") {
    st.rtb("operator RTB");
    r.body = json_ok(true, "rtb");
    return r;
  }
  if (req.method == "POST" && req.path == "/api/inhibit") {
    if (req.body.find("people") != std::string::npos) {
      st.set_inhibit_people(json_bool(req.body, "people", true));
    }
    if (req.body.find("ground") != std::string::npos) {
      st.set_inhibit_ground(json_bool(req.body, "ground", false));
    }
    if (req.body.find("latch") != std::string::npos) {
      st.set_inhibit_latch(json_bool(req.body, "latch", true));
    }
    r.body = json_ok(true, "inhibit");
    return r;
  }
  if (req.method == "POST" && req.path == "/api/classify") {
    const auto id = json_u64(req.body, "track_id", 0);
    const auto cls = class_from_json(req.body, 0);
    const auto d = st.set_operator_class(id, cls);
    r.code = d.accepted ? 200 : 400;
    r.body = std::string("{\"accepted\":") + (d.accepted ? "true" : "false") + ",\"ok\":" +
             (d.accepted ? "true" : "false") + ",\"reason\":\"" + json_escape(d.reason) +
             "\",\"inhibit_people\":" + (d.inhibit_people ? "true" : "false") + "}";
    return r;
  }
  if (req.method == "POST" && req.path == "/api/deadman") {
    st.set_deadman(json_bool(req.body, "held", true), t);
    r.body = json_ok(true, "deadman");
    return r;
  }
  if (req.method == "POST" && req.path == "/api/fire") {
    const auto d = evaluate_fire(st, L);
    if (!d.accepted) {
      r.code = 400;
      r.body = json_ok(false, d.reason);
      return r;
    }
    st.note_fire();
    r.body = json_ok(true, d.reason);
    return r;
  }
  if (req.method == "POST" && req.path == "/api/reset") {
    st.reset_sil();
    r.body = json_ok(true, "reset");
    return r;
  }

  r.body = encode_cop_json(st, L);
  return r;
}

std::string http_response(const CopReply& r) {
  std::ostringstream os;
  if (r.code == 101) {
    os << "HTTP/1.1 101 Switching Protocols\r\n" << r.extra_headers << "\r\n";
    return os.str();
  }
  os << "HTTP/1.0 " << r.code << (r.code == 200 ? " OK" : " ERR") << "\r\n"
     << "Content-Type: application/json\r\n"
     << "Access-Control-Allow-Origin: *\r\n"
     << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
     << "Access-Control-Allow-Headers: Content-Type\r\n"
     << r.extra_headers << "Content-Length: " << r.body.size() << "\r\n\r\n"
     << r.body;
  return os.str();
}

std::string ws_accept_key(std::string_view key) {
  const std::string magic = std::string(key) + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
  uint8_t digest[20];
  sha1(reinterpret_cast<const uint8_t*>(magic.data()), magic.size(), digest);
  return b64(digest, 20);
}

std::string ws_handshake_response(std::string_view key) {
  CopReply r;
  r.code = 101;
  r.extra_headers = std::string("Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ") +
                    ws_accept_key(key) + "\r\n";
  return http_response(r);
}

std::string ws_text_frame(std::string_view payload) {
  std::string f;
  f.push_back(static_cast<char>(0x81));
  const auto n = payload.size();
  if (n < 126) {
    f.push_back(static_cast<char>(n));
  } else if (n <= 0xffff) {
    f.push_back(126);
    f.push_back(static_cast<char>((n >> 8) & 0xff));
    f.push_back(static_cast<char>(n & 0xff));
  } else {
    f.push_back(127);
    for (int i = 7; i >= 0; --i) {
      f.push_back(static_cast<char>((n >> (i * 8)) & 0xff));
    }
  }
  f.append(payload.data(), payload.size());
  return f;
}

}  // namespace cuas_ground
