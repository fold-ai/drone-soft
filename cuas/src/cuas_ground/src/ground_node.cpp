#include "cuas_ground/ground_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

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

std::array<double, 36> identity_cov() {
  std::array<double, 36> a{};
  for (int i = 0; i < 6; ++i) {
    a[static_cast<size_t>(i * 6 + i)] = 1.0;
  }
  return a;
}

}  // namespace

GroundNode::GroundNode(const rclcpp::NodeOptions& options) : rclcpp::Node("ground_node", options) {
  declare_parameter("track_id", static_cast<int64_t>(42));
  declare_parameter("rate_hz", 20.0);
  declare_parameter("auto_designate", false);
  declare_parameter("auto_arm", false);
  declare_parameter("publish_tracks", true);
  declare_parameter("dropout_after_s", 0.0);
  declare_parameter("dropout_restore_after_s", 0.0);
  declare_parameter("abort_after_s", 0.0);
  declare_parameter("target_yaw_rate_rps", 0.0);
  declare_parameter("classification", 1);
  declare_parameter("target_n", 80.0);
  declare_parameter("target_e", 2.0);
  declare_parameter("target_d", -20.0);
  declare_parameter("target_vn", -12.0);
  declare_parameter("target_ve", 0.0);
  declare_parameter("target_vd", 0.0);
  declare_parameter("time_sync_quality", 3);
  declare_parameter("ingest_mode", std::string("synthetic"));
  declare_parameter("uas_sigma_m", kUasSigmaDefaultM);
  declare_parameter("bird_sigma_m", 2.5);
  declare_parameter("inject_bird", false);
  declare_parameter("bird_track_id", static_cast<int64_t>(99));
  declare_parameter("bird_n", 40.0);
  declare_parameter("bird_e", 12.0);
  declare_parameter("bird_d", -8.0);
  declare_parameter("bird_vn", 4.0);
  declare_parameter("bird_ve", 1.0);
  declare_parameter("bird_vd", 0.0);
  declare_parameter("radar_udp_port", 0);
  declare_parameter("radar_stale_s", kStaleHorizonS);

  track_id_ = static_cast<uint64_t>(get_parameter("track_id").as_int());
  auto_designate_ = get_parameter("auto_designate").as_bool();
  auto_arm_ = get_parameter("auto_arm").as_bool();
  publish_tracks_ = get_parameter("publish_tracks").as_bool();
  dropout_after_s_ = get_parameter("dropout_after_s").as_double();
  dropout_restore_after_s_ = get_parameter("dropout_restore_after_s").as_double();
  abort_after_s_ = get_parameter("abort_after_s").as_double();
  target_yaw_rate_rps_ = get_parameter("target_yaw_rate_rps").as_double();
  classification_ = static_cast<uint8_t>(get_parameter("classification").as_int());
  time_sync_quality_ = static_cast<int>(get_parameter("time_sync_quality").as_int());
  ingest_mode_ = get_parameter("ingest_mode").as_string();
  inject_bird_ = get_parameter("inject_bird").as_bool();

  target_.p = {get_parameter("target_n").as_double(), get_parameter("target_e").as_double(),
               get_parameter("target_d").as_double()};
  target_.v = {get_parameter("target_vn").as_double(), get_parameter("target_ve").as_double(),
               get_parameter("target_vd").as_double()};
  bird_.p = {get_parameter("bird_n").as_double(), get_parameter("bird_e").as_double(),
             get_parameter("bird_d").as_double()};
  bird_.v = {get_parameter("bird_vn").as_double(), get_parameter("bird_ve").as_double(),
             get_parameter("bird_vd").as_double()};

  ingest_cfg_.stale_horizon_s = get_parameter("radar_stale_s").as_double();
  ingest_cfg_.default_sigma_m = clamp_uas_sigma_m(get_parameter("uas_sigma_m").as_double());
  ingest_cfg_.time_sync_quality = time_sync_quality_;

  SilRadarConfig sil_cfg;
  sil_cfg.uas_track_id = track_id_;
  sil_cfg.bird_track_id = static_cast<uint64_t>(get_parameter("bird_track_id").as_int());
  sil_cfg.uas_sigma_m = ingest_cfg_.default_sigma_m;
  sil_cfg.bird_sigma_m = get_parameter("bird_sigma_m").as_double();
  sil_ = SilRadar(sil_cfg);

  const int udp_port = static_cast<int>(get_parameter("radar_udp_port").as_int());
  if (udp_port > 0 || ingest_mode_ == "udp") {
    const uint16_t port = udp_port > 0 ? static_cast<uint16_t>(udp_port) : kAsterixUdpPort;
    open_udp(port);
  }

  const auto qos_rel = rclcpp::QoS(10).reliable();
  const auto qos = rclcpp::QoS(20).best_effort();
  pub_des_ = create_publisher<cuas_msgs::msg::TargetDesignation>("/cuas/ground/target_designation",
                                                                qos_rel);
  pub_trk_ = create_publisher<cuas_msgs::msg::TrackUpdate>("/cuas/ground/track_update", qos);
  pub_radar_ = create_publisher<cuas_msgs::msg::TrackUpdate>("/cuas/ground/radar_tracks", qos);
  pub_op_ = create_publisher<cuas_msgs::msg::OperatorCommand>("/cuas/ground/operator_command", qos_rel);
  pub_inh_ = create_publisher<cuas_msgs::msg::SafetyInhibits>("/cuas/ground/safety_inhibits", qos_rel);
  pub_truth_ = create_publisher<cuas_msgs::msg::OwnshipState>("/cuas/ground/truth_target", qos);

  srv_des_ = create_service<cuas_msgs::srv::DesignateTarget>(
      "/cuas/ground/designate",
      std::bind(&GroundNode::on_designate, this, std::placeholders::_1, std::placeholders::_2));
  cli_arm_ = create_client<cuas_msgs::srv::RequestArmTakeoff>("/cuas/onboard/request_arm_takeoff");

  const double rate = std::max(5.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&GroundNode::tick, this));
}

void GroundNode::on_designate(const std::shared_ptr<cuas_msgs::srv::DesignateTarget::Request> req,
                              std::shared_ptr<cuas_msgs::srv::DesignateTarget::Response> res) {
  if (req->track_id == 0) {
    res->accepted = false;
    res->reason = "track_id required";
    return;
  }
  track_id_ = req->track_id;
  target_ = from_msg(req->last_state);
  designated_ = true;
  ++designation_seq_;
  res->accepted = true;
  res->reason = "designated";
  res->designation_seq = designation_seq_;

  cuas_msgs::msg::TargetDesignation d;
  d.header.stamp = now();
  d.track_id = track_id_;
  d.designated_at = d.header.stamp;
  d.frame = req->frame;
  d.last_state = req->last_state;
  d.covariance = req->covariance;
  d.classification = req->classification;
  d.engage_authorized = req->engage_authorized;
  d.designation_seq = designation_seq_;
  pub_des_->publish(d);
}

cuas_msgs::msg::TrackUpdate GroundNode::to_ros_track(const cuas::TrackUpdate& u,
                                                     uint32_t plot_seq) const {
  cuas_msgs::msg::TrackUpdate m;
  m.header.stamp = now();
  m.track_id = u.track_id;
  m.seq = u.seq;
  m.t_valid = s_to_stamp(u.t_valid_s);
  m.t_sent = s_to_stamp(u.t_sent_s);
  m.frame = static_cast<uint8_t>(u.frame);
  m.state = to_msg(u.state);
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      m.covariance[static_cast<size_t>(r * 6 + c)] = u.covariance(r, c);
    }
  }
  m.quality = static_cast<uint8_t>(u.quality);
  m.classification = static_cast<uint8_t>(u.classification);
  m.snr_db = u.snr_db;
  m.age_since_plot_s = u.age_since_plot_s;
  m.last_radar_plot_seq = plot_seq;
  m.time_sync_quality = u.time_sync_quality;
  m.engage_authorized = u.engage_authorized;
  return m;
}

cuas_msgs::msg::TrackUpdate GroundNode::make_track(double t_now) const {
  cuas_msgs::msg::TrackUpdate u;
  u.header.stamp = now();
  u.track_id = track_id_;
  u.seq = seq_;
  const double latency = 0.04;
  u.t_valid = s_to_stamp(t_now - latency);
  u.t_sent = s_to_stamp(t_now - 0.01);
  u.frame = 0;
  const auto pred = cuas::cv_predict(target_, -latency);
  u.state = to_msg(pred);
  u.covariance = identity_cov();
  u.quality = 0;
  u.classification = classification_;
  u.snr_db = 18.0f;
  u.age_since_plot_s = 0.05f;
  u.last_radar_plot_seq = seq_;
  u.time_sync_quality = time_sync_quality_;
  u.engage_authorized = classification_ == static_cast<uint8_t>(cuas::Classification::Uas);
  return u;
}

void GroundNode::open_udp(uint16_t port) {
  udp_sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (udp_sock_ < 0) {
    RCLCPP_ERROR(get_logger(), "radar UDP socket failed");
    return;
  }
  const int flags = ::fcntl(udp_sock_, F_GETFL, 0);
  ::fcntl(udp_sock_, F_SETFL, flags | O_NONBLOCK);
  const int one = 1;
  ::setsockopt(udp_sock_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  std::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (::bind(udp_sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    RCLCPP_ERROR(get_logger(), "radar UDP bind %u failed", port);
    ::close(udp_sock_);
    udp_sock_ = -1;
    return;
  }
  RCLCPP_INFO(get_logger(), "radar ingest UDP :%u (ASTERIX CAT 048/062 or JSON plots)", port);
}

void GroundNode::drain_udp(double t_now) {
  if (udp_sock_ < 0) {
    return;
  }
  uint8_t buf[2048];
  while (true) {
    const ssize_t n = ::recv(udp_sock_, buf, sizeof(buf), 0);
    if (n <= 0) {
      break;
    }
    std::vector<RadarPlot> plots;
    if (!ingest_bytes(buf, static_cast<size_t>(n), &plots)) {
      continue;
    }
    for (auto& plot : plots) {
      const auto tu = plot_to_track(plot, t_now, ingest_cfg_);
      if (!tu) {
        continue;
      }
      auto msg = to_ros_track(*tu, plot.plot_seq);
      pub_radar_->publish(msg);
      if (designated_ && publish_tracks_ && plot.track_id == track_id_ &&
          plot.classification != cuas::Classification::Bird) {
        ++seq_;
        msg.seq = seq_;
        pub_trk_->publish(msg);
      }
    }
  }
}

void GroundNode::publish_sil_radar(double t_now, double dt) {
  const double latency = 0.04;
  ++seq_;
  const auto uas_plot = sil_.inject_uas(target_, t_now - latency, seq_);
  const auto tu = plot_to_track(uas_plot, t_now, ingest_cfg_);
  if (tu && designated_ && publish_tracks_) {
    const auto msg = to_ros_track(*tu, seq_);
    pub_trk_->publish(msg);
    pub_radar_->publish(msg);
  }
  if (!inject_bird_) {
    return;
  }
  bird_ = cuas::cv_predict(bird_, dt);
  ++bird_seq_;
  const auto bird_plot = sil_.inject_bird(bird_, t_now - latency, bird_seq_);
  const auto bt = plot_to_track(bird_plot, t_now, ingest_cfg_);
  if (bt) {
    pub_radar_->publish(to_ros_track(*bt, bird_seq_));
  }
}

GroundNode::~GroundNode() {
  if (udp_sock_ >= 0) {
    ::close(udp_sock_);
    udp_sock_ = -1;
  }
}

void GroundNode::maybe_auto() {
  if (!auto_designate_ || designated_) {
    if (designated_ && auto_arm_ && !arm_sent_ &&
        cli_arm_->wait_for_service(std::chrono::milliseconds(0))) {
      auto arm = std::make_shared<cuas_msgs::srv::RequestArmTakeoff::Request>();
      arm->track_id = track_id_;
      cli_arm_->async_send_request(arm);
      arm_sent_ = true;
    }
    return;
  }
  auto req = std::make_shared<cuas_msgs::srv::DesignateTarget::Request>();
  req->track_id = track_id_;
  req->frame = 0;
  req->last_state = to_msg(target_);
  req->covariance = identity_cov();
  req->classification = classification_;
  req->engage_authorized = classification_ == static_cast<uint8_t>(cuas::Classification::Uas);
  auto res = std::make_shared<cuas_msgs::srv::DesignateTarget::Response>();
  on_designate(req, res);
}

void GroundNode::tick() {
  const double t = now().seconds();
  if (!start_set_) {
    start_s_ = t;
    start_set_ = true;
  }
  const double elapsed = t - start_s_;
  const double dt = 1.0 / std::max(5.0, get_parameter("rate_hz").as_double());
  if (std::abs(target_yaw_rate_rps_) > 1e-9) {
    const double c = std::cos(target_yaw_rate_rps_ * dt);
    const double s = std::sin(target_yaw_rate_rps_ * dt);
    const double vn = target_.v.x();
    const double ve = target_.v.y();
    target_.v.x() = c * vn - s * ve;
    target_.v.y() = s * vn + c * ve;
  }
  target_ = cuas::cv_predict(target_, dt);

  maybe_auto();

  cuas_msgs::msg::SafetyInhibits inh;
  inh.header.stamp = now();
  inh.site_clear = true;
  pub_inh_->publish(inh);

  cuas_msgs::msg::OwnshipState truth;
  truth.header.stamp = now();
  truth.state = to_msg(target_);
  truth.frame = 0;
  pub_truth_->publish(truth);

  if (abort_after_s_ > 0.0 && elapsed >= abort_after_s_ && !abort_sent_) {
    cuas_msgs::msg::OperatorCommand op;
    op.header.stamp = now();
    op.command = 3;
    op.track_id = track_id_;
    op.note = "SIL abort";
    pub_op_->publish(op);
    abort_sent_ = true;
  }

  const bool dropped = dropout_after_s_ > 0.0 && elapsed >= dropout_after_s_ &&
                       (dropout_restore_after_s_ <= 0.0 || elapsed < dropout_restore_after_s_);
  if (udp_sock_ >= 0) {
    drain_udp(t);
  }
  if (ingest_mode_ == "udp") {
    return;
  }
  if (dropped || !publish_tracks_) {
    return;
  }
  if (ingest_mode_ == "sil_radar") {
    publish_sil_radar(t, dt);
    return;
  }
  if (designated_) {
    ++seq_;
    pub_trk_->publish(make_track(t));
  }
}

}  // namespace cuas_ground
