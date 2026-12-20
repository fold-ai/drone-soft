#include "cuas_ground/ground_node.hpp"

#include "cuas_core/types.hpp"
#include "cuas_ground/cop_api.hpp"
#include "cuas_ground/sil_asterix.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string_view>

namespace cuas_ground {
namespace {

builtin_interfaces::msg::Time s_to_stamp(double s) {
  builtin_interfaces::msg::Time t;
  if (!std::isfinite(s) || s < 0.0) {
    return t;
  }
  const auto sec = static_cast<int32_t>(s);
  t.sec = sec;
  t.nanosec = static_cast<uint32_t>((s - static_cast<double>(sec)) * 1e9);
  return t;
}

cuas::KinematicState from_msg(const cuas_msgs::msg::KinematicState& m) {
  cuas::KinematicState s;
  s.p = {m.position[0], m.position[1], m.position[2]};
  s.v = {m.velocity[0], m.velocity[1], m.velocity[2]};
  s.a = {m.acceleration[0], m.acceleration[1], m.acceleration[2]};
  s.accel_valid = m.acceleration_valid;
  return s;
}

cuas_msgs::msg::KinematicState to_msg(const cuas::KinematicState& s) {
  cuas_msgs::msg::KinematicState m;
  m.position = {s.p.x(), s.p.y(), s.p.z()};
  m.velocity = {s.v.x(), s.v.y(), s.v.z()};
  m.acceleration = {s.a.x(), s.a.y(), s.a.z()};
  m.acceleration_valid = s.accel_valid;
  return m;
}

std::array<double, 36> cov_to_array(const cuas::Mat6& P) {
  std::array<double, 36> a{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      a[static_cast<size_t>(r * 6 + c)] = P(r, c);
    }
  }
  return a;
}

cuas::Mat6 cov_from_array(const std::array<double, 36>& a) {
  cuas::Mat6 P;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      P(r, c) = a[static_cast<size_t>(r * 6 + c)];
    }
  }
  return P;
}

}  // namespace

GroundNode::GroundNode(const rclcpp::NodeOptions& options) : rclcpp::Node("ground_node", options) {
  declare_parameter("track_id", static_cast<int64_t>(42));
  declare_parameter("rate_hz", 20.0);
  declare_parameter("auto_designate", false);
  declare_parameter("auto_arm", false);
  declare_parameter("auto_deadman", false);
  declare_parameter("publish_tracks", true);
  declare_parameter("dropout_after_s", 0.0);
  declare_parameter("dropout_restore_after_s", 0.0);
  declare_parameter("abort_after_s", 0.0);
  declare_parameter("target_yaw_rate_rps", 0.0);
  declare_parameter("classification", 1);
  declare_parameter("time_sync_quality", 3);
  declare_parameter("radar_source", std::string("synthetic"));
  declare_parameter("asterix_port", 8600);
  declare_parameter("http_port", 8090);
  declare_parameter("http_bind", std::string("127.0.0.1"));
  declare_parameter("site_clear", true);
  declare_parameter("ingest_mode", std::string("synthetic"));
  declare_parameter("radar_udp_port", 45210);
  declare_parameter("inject_bird", false);
  declare_parameter("inject_person", true);
  declare_parameter("uas_sigma_m", 2.0);
  declare_parameter("sil_asterix_cat", std::string("62"));
  declare_parameter("target_n", 80.0);
  declare_parameter("target_e", 2.0);
  declare_parameter("target_d", -20.0);
  declare_parameter("target_vn", -12.0);
  declare_parameter("target_ve", 0.0);
  declare_parameter("target_vd", 0.0);
  declare_parameter("bird_n", 60.0);
  declare_parameter("bird_e", 40.0);
  declare_parameter("bird_d", -15.0);
  declare_parameter("bird_vn", 2.0);
  declare_parameter("bird_ve", 8.0);
  declare_parameter("bird_vd", 0.0);
  declare_parameter("site_lat", 41.3915);
  declare_parameter("site_lon", -74.6872);
  declare_parameter("site_ring_m", 2000.0);
  declare_parameter("site_name", std::string("SITE-1"));

  sil_track_id_ = static_cast<uint64_t>(get_parameter("track_id").as_int());
  auto_designate_ = get_parameter("auto_designate").as_bool();
  auto_arm_ = get_parameter("auto_arm").as_bool();
  auto_deadman_ = get_parameter("auto_deadman").as_bool() || auto_designate_;
  publish_tracks_ = get_parameter("publish_tracks").as_bool();
  dropout_after_s_ = get_parameter("dropout_after_s").as_double();
  dropout_restore_after_s_ = get_parameter("dropout_restore_after_s").as_double();
  abort_after_s_ = get_parameter("abort_after_s").as_double();

  GroundStation::Config cfg;
  cfg.track_rate_hz = std::max(5.0, get_parameter("rate_hz").as_double());
  cfg.time_sync_quality = static_cast<int>(get_parameter("time_sync_quality").as_int());
  station_ = GroundStation(cfg);
  station_.set_site_clear(get_parameter("site_clear").as_bool());

  const auto src = get_parameter("radar_source").as_string();
  const auto ingest = get_parameter("ingest_mode").as_string();
  const bool udp = src == "udp" || src == "asterix_stub" || ingest == "udp";
  const bool sil_udp = ingest == "sil_radar" || src == "sil_radar";
  SyntheticRadar::Config syn;
  syn.drone_n = get_parameter("target_n").as_double();
  syn.drone_e = get_parameter("target_e").as_double();
  syn.drone_d = get_parameter("target_d").as_double();
  syn.drone_vn = get_parameter("target_vn").as_double();
  syn.drone_ve = get_parameter("target_ve").as_double();
  syn.drone_vd = get_parameter("target_vd").as_double();
  syn.bird_n = get_parameter("bird_n").as_double();
  syn.bird_e = get_parameter("bird_e").as_double();
  syn.bird_d = get_parameter("bird_d").as_double();
  syn.bird_vn = get_parameter("bird_vn").as_double();
  syn.bird_ve = get_parameter("bird_ve").as_double();
  syn.bird_vd = get_parameter("bird_vd").as_double();
  if (sil_udp) {
    SilUdpRadarSource::Config sc;
    int port = static_cast<int>(get_parameter("radar_udp_port").as_int());
    if (port <= 0) {
      port = kAsterixUdpPort;
    }
    sc.bind_port = static_cast<uint16_t>(port);
    sc.wire = sil_wire_from_name(get_parameter("sil_asterix_cat").as_string());
    sc.inject_bird = get_parameter("inject_bird").as_bool();
    sc.inject_person = get_parameter("inject_person").as_bool();
    sc.uas_sigma_m = get_parameter("uas_sigma_m").as_double();
    sc.truth = syn;
    radar_ = std::make_unique<SilUdpRadarSource>(sc);
  } else if (udp) {
    const int port = ingest == "udp" ? get_parameter("radar_udp_port").as_int()
                                     : get_parameter("asterix_port").as_int();
    radar_ = std::make_unique<UdpRadarSource>(static_cast<uint16_t>(port));
  } else {
    radar_ = std::make_unique<SyntheticRadar>(syn);
  }
  station_.set_radar_source_name(radar_->name());
  site_lat_ = get_parameter("site_lat").as_double();
  site_lon_ = get_parameter("site_lon").as_double();
  site_ring_m_ = get_parameter("site_ring_m").as_double();
  site_name_ = get_parameter("site_name").as_string();

  const auto qos_rel = rclcpp::QoS(10).reliable();
  const auto qos_des = rclcpp::QoS(1).reliable().transient_local();
  const auto qos = rclcpp::QoS(20).best_effort();
  pub_des_ = create_publisher<cuas_msgs::msg::TargetDesignation>("/cuas/ground/target_designation",
                                                                qos_des);
  pub_trk_ = create_publisher<cuas_msgs::msg::TrackUpdate>("/cuas/ground/track_update", qos);
  pub_op_ = create_publisher<cuas_msgs::msg::OperatorCommand>("/cuas/ground/operator_command", qos_rel);
  pub_inh_ = create_publisher<cuas_msgs::msg::SafetyInhibits>("/cuas/ground/safety_inhibits", qos_rel);
  pub_truth_ = create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);
  pub_list_ = create_publisher<cuas_msgs::msg::RadarTrackArray>("/cuas/ground/tracks", qos_rel);
  pub_status_ = create_publisher<cuas_msgs::msg::GroundStationStatus>("/cuas/ground/status", qos_rel);

  srv_des_ = create_service<cuas_msgs::srv::DesignateTarget>(
      "/cuas/ground/designate",
      std::bind(&GroundNode::on_designate, this, std::placeholders::_1, std::placeholders::_2));
  srv_abort_ = create_service<cuas_msgs::srv::AbortEngage>(
      "/cuas/ground/abort",
      std::bind(&GroundNode::on_abort, this, std::placeholders::_1, std::placeholders::_2));
  srv_class_ = create_service<cuas_msgs::srv::SetOperatorClass>(
      "/cuas/ground/classify",
      std::bind(&GroundNode::on_classify, this, std::placeholders::_1, std::placeholders::_2));
  cli_arm_ = create_client<cuas_msgs::srv::RequestArmTakeoff>("/cuas/onboard/request_arm_takeoff");

  sub_op_ = create_subscription<cuas_msgs::msg::OperatorCommand>(
      "/cuas/ground/operator_ui", qos_rel,
      std::bind(&GroundNode::on_operator_topic, this, std::placeholders::_1));
  sub_mode_ = create_subscription<cuas_msgs::msg::MissionMode>(
      "/cuas/onboard/mission_mode", qos_rel,
      std::bind(&GroundNode::on_air_mode, this, std::placeholders::_1));
  sub_seek_ = create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos,
      std::bind(&GroundNode::on_seeker, this, std::placeholders::_1));
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&GroundNode::on_ownship, this, std::placeholders::_1));
  const auto qos_can = rclcpp::QoS(1).reliable().transient_local();
  sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
      "/cuas/canister/status", qos_can, std::bind(&GroundNode::on_canister, this, std::placeholders::_1));

  http_port_ = static_cast<uint16_t>(get_parameter("http_port").as_int());
  http_bind_ = get_parameter("http_bind").as_string();
  if (http_port_ > 0) {
    http_fd_ = open_http();
  }

  const double rate = std::max(5.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&GroundNode::tick, this));
  watchdog_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
    std::lock_guard<std::mutex> lock(mu_);
    if (station_.hitl().abort_latched) {
      return;
    }
    if (auto_deadman_ || station_.hitl().deadman_held) {
      const double t = now().seconds();
      station_.set_deadman(true, t);
      cuas_msgs::msg::OperatorCommand op;
      op.header.stamp = now();
      op.command = static_cast<uint8_t>(HitlCommand::Watchdog);
      if (const auto d = station_.designation()) {
        op.track_id = d->track_id;
      }
      op.note = "dead-man";
      pub_op_->publish(op);
    }
  });

  RCLCPP_INFO(get_logger(),
              "ground station radar=%s http=:%u (designate/arm/abort/inhibit HITL; no EMP)",
              radar_->name(), http_port_);
}

GroundNode::~GroundNode() {
  for (int fd : ws_fds_) {
    if (fd >= 0) {
      ::close(fd);
    }
  }
  if (http_fd_ >= 0) {
    ::close(http_fd_);
  }
}

void GroundNode::on_air_mode(const cuas_msgs::msg::MissionMode::SharedPtr msg) {
  air_mode_ = msg->mode;
  air_mode_name_ = cuas::mode_name(static_cast<cuas::Mode>(msg->mode));
  effector_arm_ = msg->effector_arm;
  fire_ok_ = msg->fire_ok;
}

void GroundNode::on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  ownship_valid_ = true;
  own_n_ = msg->state.position[0];
  own_e_ = msg->state.position[1];
  own_d_ = msg->state.position[2];
  own_vn_ = msg->state.velocity[0];
  own_ve_ = msg->state.velocity[1];
  own_vd_ = msg->state.velocity[2];
  own_yaw_ = msg->yaw;
}

void GroundNode::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_phase_ = msg->phase;
  canister_phase_name_ = msg->phase_name;
  canister_gps_ok_ = msg->gps_ok;
  canister_att_ok_ = msg->att_ok;
  canister_hatch_open_ = msg->hatch_open;
  canister_airborne_ = msg->airborne;
  canister_reason_ = msg->reason;
}

void GroundNode::on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg) {
  lock_quality_ = static_cast<float>(msg->quality);
  seeker_locked_ = msg->locked;
  seeker_track_id_ = msg->associated_track_id;
  seeker_az_ = static_cast<float>(msg->az_rad);
  seeker_el_ = static_cast<float>(msg->el_rad);
}

void GroundNode::on_operator_topic(const cuas_msgs::msg::OperatorCommand::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mu_);
  const double t = now().seconds();
  switch (msg->command) {
    case 3:
      station_.abort(msg->note.empty() ? "operator abort" : msg->note.c_str());
      break;
    case 4:
      station_.set_inhibit_latch(true);
      break;
    case 5:
      station_.set_inhibit_latch(false);
      break;
    case 6:
      // Fire is HITL-gated in /api/fire (evaluate_fire); topic path is not a fire permit.
      break;
    case 7:
      station_.set_deadman(true, t);
      break;
    case 8:
      station_.rtb(msg->note.empty() ? "operator RTB" : msg->note.c_str());
      break;
    default:
      break;
  }
}

void GroundNode::on_designate(const std::shared_ptr<cuas_msgs::srv::DesignateTarget::Request> req,
                              std::shared_ptr<cuas_msgs::srv::DesignateTarget::Response> res) {
  std::lock_guard<std::mutex> lock(mu_);
  DesignateRequest r;
  r.track_id = req->track_id;
  r.classification = static_cast<cuas::Classification>(req->classification);
  r.engage_authorized = req->engage_authorized;
  r.last_state = from_msg(req->last_state);
  r.covariance = cov_from_array(req->covariance);
  r.frame = static_cast<cuas::Frame>(req->frame);
  r.t_now_s = now().seconds();
  const auto d = station_.designate_from_request(r);
  res->accepted = d.accepted;
  res->reason = d.reason;
  res->designation_seq = d.designation.designation_seq;
  if (d.accepted) {
    publish_designation(d.designation);
    cuas_msgs::msg::OperatorCommand op;
    op.header.stamp = now();
    op.command = static_cast<uint8_t>(HitlCommand::Designate);
    op.track_id = d.designation.track_id;
    op.note = "designate";
    pub_op_->publish(op);
  }
}

void GroundNode::on_abort(const std::shared_ptr<cuas_msgs::srv::AbortEngage::Request> req,
                          std::shared_ptr<cuas_msgs::srv::AbortEngage::Response> res) {
  std::lock_guard<std::mutex> lock(mu_);
  station_.abort(req->note.empty() ? "HITL abort" : req->note.c_str());
  res->accepted = true;
  res->reason = station_.hitl().abort_note;
}

void GroundNode::on_classify(const std::shared_ptr<cuas_msgs::srv::SetOperatorClass::Request> req,
                             std::shared_ptr<cuas_msgs::srv::SetOperatorClass::Response> res) {
  std::lock_guard<std::mutex> lock(mu_);
  const auto d = station_.set_operator_class(req->track_id,
                                            static_cast<cuas::Classification>(req->classification));
  res->accepted = d.accepted;
  res->reason = d.reason;
  res->inhibit_people = d.inhibit_people;
}

void GroundNode::publish_designation(const cuas::Designation& d) {
  cuas_msgs::msg::TargetDesignation msg;
  msg.header.stamp = now();
  msg.track_id = d.track_id;
  msg.designated_at = s_to_stamp(d.designated_at_s);
  msg.frame = static_cast<uint8_t>(d.frame);
  msg.last_state = to_msg(d.last_state);
  msg.covariance = cov_to_array(d.covariance);
  msg.classification = static_cast<uint8_t>(d.classification);
  msg.engage_authorized = d.engage_authorized;
  msg.designation_seq = d.designation_seq;
  pub_des_->publish(msg);
}

void GroundNode::maybe_auto() {
  if (!auto_designate_ || station_.designation()) {
    if (const auto des = station_.designation()) {
      if (air_mode_ == static_cast<uint8_t>(cuas::Mode::Idle)) {
        publish_designation(*des);
      }
      const bool waiting_for_flight =
          air_mode_ <= static_cast<uint8_t>(cuas::Mode::Designated);
      if (auto_arm_ && !arm_sent_ && waiting_for_flight &&
          cli_arm_->wait_for_service(std::chrono::milliseconds(0))) {
        auto arm = std::make_shared<cuas_msgs::srv::RequestArmTakeoff::Request>();
        arm->track_id = des->track_id;
        const auto decision = station_.request_arm(arm->track_id);
        if (decision.accepted) {
          cli_arm_->async_send_request(arm);
          arm_sent_ = true;
        }
      }
    }
    return;
  }
  const auto d = station_.designate(sil_track_id_, cuas::Classification::Uas, true, now().seconds());
  if (!d.accepted) {
    return;
  }
  publish_designation(d.designation);
}

void GroundNode::publish_hitl_outputs() {
  std::string note;
  const uint8_t cmd = station_.take_pending_command(&note);
  if (cmd != 0) {
    cuas_msgs::msg::OperatorCommand op;
    op.header.stamp = now();
    op.command = cmd;
    if (const auto d = station_.designation()) {
      op.track_id = d->track_id;
    }
    op.note = note;
    pub_op_->publish(op);
  }

  cuas_msgs::msg::SafetyInhibits inh;
  inh.header.stamp = now();
  inh.inhibit_people = station_.hitl().inhibit_people;
  inh.inhibit_ground = station_.hitl().inhibit_ground;
  inh.site_clear = station_.hitl().site_clear && !station_.hitl().abort_latched;
  pub_inh_->publish(inh);

  const auto snap = station_.snapshot();
  cuas_msgs::msg::RadarTrackArray list;
  list.header.stamp = now();
  list.radar_source = snap.radar_source;
  for (const auto& t : snap.tracks) {
    cuas_msgs::msg::RadarTrack rt;
    rt.header.stamp = now();
    rt.track_id = t.plot.track_id;
    rt.classification = static_cast<uint8_t>(t.plot.class_hint);
    rt.operator_class = static_cast<uint8_t>(t.operator_class);
    rt.quality = static_cast<uint8_t>(t.plot.quality);
    rt.snr_db = t.plot.snr_db;
    rt.age_since_plot_s = t.plot.age_since_plot_s;
    rt.plot_seq = t.plot.plot_seq;
    rt.state = to_msg(t.plot.state);
    rt.covariance = cov_to_array(t.plot.covariance);
    rt.designated = t.designated;
    rt.engage_ok = engage_class_ok(t.operator_class);
    rt.source = snap.radar_source;
    list.tracks.push_back(rt);
  }
  pub_list_->publish(list);

  cuas_msgs::msg::GroundStationStatus st;
  st.header.stamp = now();
  st.designated = snap.designated;
  st.designated_track_id = snap.designated_track_id;
  st.designation_seq = snap.designation_seq;
  st.engage_authorized = snap.engage_authorized;
  st.abort_latched = snap.abort_latched;
  st.inhibit_latched = snap.inhibit_latched;
  st.inhibit_people = snap.inhibit_people;
  st.inhibit_ground = snap.inhibit_ground;
  st.site_clear = snap.site_clear;
  st.deadman_ok = snap.deadman_ok;
  st.arm_requested = snap.arm_requested;
  st.operator_class = static_cast<uint8_t>(snap.operator_class);
  st.radar_source = snap.radar_source;
  st.radar_track_count = snap.radar_track_count;
  st.air_mode = air_mode_;
  st.air_mode_name = air_mode_name_;
  st.lock_quality = lock_quality_;
  st.seeker_locked = seeker_locked_;
  st.seeker_track_id = seeker_track_id_;
  st.seeker_az_rad = seeker_az_;
  st.seeker_el_rad = seeker_el_;
  st.abort_note = snap.abort_note;
  st.legal_banner = "NET/INERT — no EMP/HPM";
  pub_status_->publish(st);
}

void GroundNode::tick() {
  const double t = now().seconds();
  std::lock_guard<std::mutex> lock(mu_);
  if (!start_set_) {
    start_s_ = t;
    start_set_ = true;
  }
  const double elapsed = t - start_s_;

  const bool radio_drop =
      SyntheticRadar::sil_radio_dropout(elapsed, dropout_after_s_, dropout_restore_after_s_);
  radar_->set_dropout(sil_track_id_, radio_drop);
  auto plots = radar_->poll(t);
  if (radio_drop) {
    plots.clear();
  }
  station_.ingest_plots(plots, t);
  maybe_auto();
  if (auto_deadman_) {
    station_.set_deadman(true, t);
  }
  station_.tick(t);

  if (abort_after_s_ > 0.0 && elapsed >= abort_after_s_ && !abort_sent_) {
    station_.abort("SIL abort");
    abort_sent_ = true;
  }

  publish_hitl_outputs();

  if (const auto* tgt = station_.track(sil_track_id_)) {
    cuas_msgs::msg::OwnshipState truth;
    truth.header.stamp = now();
    truth.state = to_msg(tgt->plot.state);
    truth.frame = 0;
    pub_truth_->publish(truth);
  }

  if (publish_tracks_ && !radio_drop) {
    if (const auto u = station_.make_uplink(t)) {
      cuas_msgs::msg::TrackUpdate m;
      m.header.stamp = now();
      m.track_id = u->track_id;
      m.seq = u->seq;
      m.t_valid = s_to_stamp(u->t_valid_s);
      m.t_sent = s_to_stamp(u->t_sent_s);
      m.frame = static_cast<uint8_t>(u->frame);
      m.state = to_msg(u->state);
      m.covariance = cov_to_array(u->covariance);
      m.quality = static_cast<uint8_t>(u->quality);
      m.classification = static_cast<uint8_t>(u->classification);
      m.snr_db = u->snr_db;
      m.age_since_plot_s = u->age_since_plot_s;
      m.time_sync_quality = u->time_sync_quality;
      m.engage_authorized = u->engage_authorized;
      m.uplink_latency_ns = u->uplink_latency_ns;
      pub_trk_->publish(m);
    }
  }

  poll_http();
  broadcast_ws();
}

CopLive GroundNode::cop_live() const {
  CopLive L;
  L.air_mode = air_mode_;
  L.air_mode_name = air_mode_name_;
  L.lock_quality = lock_quality_;
  L.seeker_locked = seeker_locked_;
  L.seeker_track_id = seeker_track_id_;
  L.seeker_az_rad = seeker_az_;
  L.seeker_el_rad = seeker_el_;
  L.effector_arm = effector_arm_;
  L.fire_ok = fire_ok_;
  L.ownship_valid = ownship_valid_;
  L.own_n = own_n_;
  L.own_e = own_e_;
  L.own_d = own_d_;
  L.own_vn = own_vn_;
  L.own_ve = own_ve_;
  L.own_vd = own_vd_;
  L.own_yaw = own_yaw_;
  L.site_lat = site_lat_;
  L.site_lon = site_lon_;
  L.site_ring_m = site_ring_m_;
  L.site_name = site_name_;
  L.canister_phase = canister_phase_;
  L.canister_phase_name = canister_phase_name_;
  L.canister_gps_ok = canister_gps_ok_;
  L.canister_att_ok = canister_att_ok_;
  L.canister_hatch_open = canister_hatch_open_;
  L.canister_airborne = canister_airborne_;
  L.canister_reason = canister_reason_;
  return L;
}

int GroundNode::open_http() {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    return -1;
  }
  const int yes = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  const int flags = ::fcntl(fd, F_GETFL, 0);
  ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(http_port_);
  if (http_bind_ == "0.0.0.0" || http_bind_ == "*") {
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
  } else {
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  }
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(fd, 8) < 0) {
    RCLCPP_WARN(get_logger(), "ground HTTP bind %s:%u failed", http_bind_.c_str(), http_port_);
    ::close(fd);
    return -1;
  }
  return fd;
}

void GroundNode::broadcast_ws() {
  if (ws_fds_.empty()) {
    return;
  }
  const auto frame = ws_text_frame(encode_cop_json(station_, cop_live()));
  std::vector<int> keep;
  keep.reserve(ws_fds_.size());
  for (int fd : ws_fds_) {
    const ssize_t n = ::send(fd, frame.data(), frame.size(), MSG_NOSIGNAL);
    if (n == static_cast<ssize_t>(frame.size())) {
      keep.push_back(fd);
    } else {
      ::close(fd);
    }
  }
  ws_fds_.swap(keep);
}

void GroundNode::poll_http() {
  if (http_fd_ < 0) {
    return;
  }
  for (;;) {
    sockaddr_in from{};
    socklen_t len = sizeof(from);
    const int cfd = ::accept(http_fd_, reinterpret_cast<sockaddr*>(&from), &len);
    if (cfd < 0) {
      break;
    }
    const int flags = ::fcntl(cfd, F_GETFL, 0);
    ::fcntl(cfd, F_SETFL, flags | O_NONBLOCK);
    if (!handle_http(cfd)) {
      ::close(cfd);
    }
  }
}

bool GroundNode::handle_http(int fd) {
  char buf[4096];
  const ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
  if (n <= 0) {
    return false;
  }
  buf[n] = 0;
  CopRequest req;
  if (!parse_http_request(std::string_view(buf, static_cast<size_t>(n)), &req)) {
    return false;
  }
  CopLive live = cop_live();
  const auto reply = dispatch_cop(station_, &live, req);
  if (req.method == "POST" && req.path == "/api/designate") {
    if (const auto d = station_.designation()) {
      publish_designation(*d);
    }
  }
  if (req.method == "POST" && req.path == "/api/arm" && reply.code == 200) {
    if (cli_arm_->wait_for_service(std::chrono::milliseconds(0))) {
      auto arm = std::make_shared<cuas_msgs::srv::RequestArmTakeoff::Request>();
      arm->track_id = station_.designation() ? station_.designation()->track_id : sil_track_id_;
      cli_arm_->async_send_request(arm);
    }
  }
  if (req.method == "POST" && req.path == "/api/fire" && reply.code == 200) {
    cuas_msgs::msg::OperatorCommand op;
    op.header.stamp = now();
    op.command = static_cast<uint8_t>(HitlCommand::Fire);
    if (const auto d = station_.designation()) {
      op.track_id = d->track_id;
    }
    op.note = "HITL fire net/inert";
    pub_op_->publish(op);
    std::string unused;
    station_.take_pending_command(&unused);
  }
  if (req.method == "POST" && req.path == "/api/reset" && reply.code == 200) {
    arm_sent_ = false;
    cuas_msgs::msg::OperatorCommand op;
    op.header.stamp = now();
    op.command = static_cast<uint8_t>(HitlCommand::Reset);
    op.note = "SIL reset";
    pub_op_->publish(op);
    std::string unused;
    station_.take_pending_command(&unused);
  }
  const auto wire = http_response(reply);
  ::send(fd, wire.data(), wire.size(), MSG_NOSIGNAL);
  if (reply.keep_ws) {
    ws_fds_.push_back(fd);
    return true;
  }
  return false;
}

}  // namespace cuas_ground
