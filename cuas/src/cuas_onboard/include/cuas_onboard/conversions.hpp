#pragma once

#include "cuas_core/types.hpp"

#include "cuas_msgs/msg/kinematic_state.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/msg/track_update.hpp"

#include <array>
#include <builtin_interfaces/msg/time.hpp>
#include <cmath>

namespace cuas_onboard {

inline double stamp_to_s(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

inline builtin_interfaces::msg::Time s_to_stamp(double s) {
  builtin_interfaces::msg::Time t;
  if (!std::isfinite(s) || s < 0.0) {
    return t;
  }
  const auto sec = static_cast<int32_t>(s);
  t.sec = sec;
  t.nanosec = static_cast<uint32_t>((s - static_cast<double>(sec)) * 1e9);
  return t;
}

inline cuas::KinematicState from_msg(const cuas_msgs::msg::KinematicState& m) {
  cuas::KinematicState s;
  s.p = {m.position[0], m.position[1], m.position[2]};
  s.v = {m.velocity[0], m.velocity[1], m.velocity[2]};
  s.a = {m.acceleration[0], m.acceleration[1], m.acceleration[2]};
  s.accel_valid = m.acceleration_valid;
  return s;
}

inline cuas_msgs::msg::KinematicState to_msg(const cuas::KinematicState& s) {
  cuas_msgs::msg::KinematicState m;
  m.position = {s.p.x(), s.p.y(), s.p.z()};
  m.velocity = {s.v.x(), s.v.y(), s.v.z()};
  m.acceleration = {s.a.x(), s.a.y(), s.a.z()};
  m.acceleration_valid = s.accel_valid;
  return m;
}

inline cuas::Mat6 cov_from_array(const std::array<double, 36>& a) {
  cuas::Mat6 P;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      P(r, c) = a[static_cast<size_t>(r * 6 + c)];
    }
  }
  return P;
}

inline std::array<double, 36> cov_to_array(const cuas::Mat6& P) {
  std::array<double, 36> a{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      a[static_cast<size_t>(r * 6 + c)] = P(r, c);
    }
  }
  return a;
}

inline cuas::Designation from_msg(const cuas_msgs::msg::TargetDesignation& m) {
  cuas::Designation d;
  d.track_id = m.track_id;
  d.designated_at_s = stamp_to_s(m.designated_at);
  d.last_state = from_msg(m.last_state);
  d.covariance = cov_from_array(m.covariance);
  d.classification = static_cast<cuas::Classification>(m.classification);
  d.engage_authorized = m.engage_authorized;
  d.designation_seq = m.designation_seq;
  d.frame = static_cast<cuas::Frame>(m.frame);
  return d;
}

inline cuas::TrackUpdate from_msg(const cuas_msgs::msg::TrackUpdate& m) {
  cuas::TrackUpdate u;
  u.track_id = m.track_id;
  u.seq = m.seq;
  u.t_valid_s = stamp_to_s(m.t_valid);
  u.t_sent_s = stamp_to_s(m.t_sent);
  u.t_receive_s = stamp_to_s(m.t_receive);
  u.frame = static_cast<cuas::Frame>(m.frame);
  u.state = from_msg(m.state);
  u.covariance = cov_from_array(m.covariance);
  u.quality = static_cast<cuas::TrackQuality>(m.quality);
  u.classification = static_cast<cuas::Classification>(m.classification);
  u.snr_db = m.snr_db;
  u.age_since_plot_s = m.age_since_plot_s;
  u.uplink_latency_ns = m.uplink_latency_ns;
  u.time_sync_quality = m.time_sync_quality;
  u.engage_authorized = m.engage_authorized;
  return u;
}

inline cuas::SeekerMeasurement from_msg(const cuas_msgs::msg::SeekerMeasurement& m) {
  cuas::SeekerMeasurement s;
  s.t_s = stamp_to_s(m.header.stamp);
  s.locked = m.locked;
  s.associated = m.associated;
  s.range_m = m.range_m;
  s.range_valid = m.range_valid;
  s.range_to_go_s = m.range_to_go_s;
  s.az_rad = m.az_rad;
  s.el_rad = m.el_rad;
  s.los_rate_az = m.los_rate_az;
  s.los_rate_el = m.los_rate_el;
  s.quality = m.quality;
  s.associated_track_id = m.associated_track_id;
  s.bbox_u = m.bbox_u;
  s.bbox_v = m.bbox_v;
  s.bbox_w = m.bbox_w;
  s.bbox_h = m.bbox_h;
  s.classification = static_cast<cuas::Classification>(m.classification);
  s.nis = m.nis;
  s.confirm_hits = m.confirm_hits;
  s.ambiguous = m.ambiguous;
  s.in_fov = m.in_fov;
  s.yaw_err_rad = m.yaw_err_rad;
  return s;
}

inline cuas::Ownship from_msg(const cuas_msgs::msg::OwnshipState& m) {
  cuas::Ownship o;
  o.t_s = stamp_to_s(m.header.stamp);
  o.state = from_msg(m.state);
  o.yaw_rad = m.yaw;
  o.qw = m.q[0];
  o.qx = m.q[1];
  o.qy = m.q[2];
  o.qz = m.q[3];
  o.valid = true;
  return o;
}

}  // namespace cuas_onboard
