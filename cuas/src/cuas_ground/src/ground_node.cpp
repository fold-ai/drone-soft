#include "cuas_ground/ground_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>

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
  declare_parameter("abort_after_s", 0.0);
  declare_parameter("target_n", 80.0);
  declare_parameter("target_e", 2.0);
  declare_parameter("target_d", -20.0);
  declare_parameter("target_vn", -12.0);
  declare_parameter("target_ve", 0.0);
  declare_parameter("target_vd", 0.0);
  declare_parameter("time_sync_quality", 3);

  track_id_ = static_cast<uint64_t>(get_parameter("track_id").as_int());
  auto_designate_ = get_parameter("auto_designate").as_bool();
  auto_arm_ = get_parameter("auto_arm").as_bool();
  publish_tracks_ = get_parameter("publish_tracks").as_bool();
  dropout_after_s_ = get_parameter("dropout_after_s").as_double();
  abort_after_s_ = get_parameter("abort_after_s").as_double();
  time_sync_quality_ = static_cast<int>(get_parameter("time_sync_quality").as_int());

  target_.p = {get_parameter("target_n").as_double(), get_parameter("target_e").as_double(),
               get_parameter("target_d").as_double()};
  target_.v = {get_parameter("target_vn").as_double(), get_parameter("target_ve").as_double(),
               get_parameter("target_vd").as_double()};

  const auto qos_rel = rclcpp::QoS(10).reliable();
  const auto qos = rclcpp::QoS(20).best_effort();
  pub_des_ = create_publisher<cuas_msgs::msg::TargetDesignation>("/cuas/ground/target_designation",
                                                                qos_rel);
  pub_trk_ = create_publisher<cuas_msgs::msg::TrackUpdate>("/cuas/ground/track_update", qos);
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
  u.classification = 1;
  u.snr_db = 18.0f;
  u.age_since_plot_s = 0.05f;
  u.time_sync_quality = time_sync_quality_;
  u.engage_authorized = true;
  return u;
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
  req->classification = 1;
  req->engage_authorized = true;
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

  const bool drop = dropout_after_s_ > 0.0 && elapsed >= dropout_after_s_;
  if (designated_ && publish_tracks_ && !drop) {
    ++seq_;
    pub_trk_->publish(make_track(t));
  }
}

}  // namespace cuas_ground
