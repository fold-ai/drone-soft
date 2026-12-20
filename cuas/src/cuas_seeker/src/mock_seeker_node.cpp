#include "cuas_seeker/mock_seeker_node.hpp"

#include <algorithm>
#include <chrono>

namespace cuas_seeker {

MockSeekerNode::MockSeekerNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("mock_seeker", options) {
  declare_parameter("enabled", true);
  declare_parameter("rate_hz", 40.0);
  declare_parameter("lock_range_m", 400.0);
  declare_parameter("track_id", static_cast<int64_t>(42));
  declare_parameter("gimbal_slaved", true);
  declare_parameter("classification", 1);  // 1=UAS, 2=bird, 4=person
  declare_parameter("require_canister_launch", false);

  enabled_ = get_parameter("enabled").as_bool();
  track_id_ = static_cast<uint64_t>(get_parameter("track_id").as_int());
  require_canister_launch_ = get_parameter("require_canister_launch").as_bool();
  canister_airborne_ = !require_canister_launch_;
  canister_hatch_open_ = !require_canister_launch_;

  cuas::MockEoIrConfig cfg;
  cfg.lock_range_m = get_parameter("lock_range_m").as_double();
  cfg.gimbal_slaved = get_parameter("gimbal_slaved").as_bool();
  cfg.tube_fov_clear = seeker_lock_allowed();
  seeker_ = cuas::MockEoIrSeeker(cfg);

  const auto qos = rclcpp::QoS(20).best_effort();
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&MockSeekerNode::on_ownship, this, std::placeholders::_1));
  sub_truth_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/ground/truth_target", qos, std::bind(&MockSeekerNode::on_truth, this, std::placeholders::_1));
  if (require_canister_launch_) {
    const auto qos_can = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_can,
        std::bind(&MockSeekerNode::on_canister, this, std::placeholders::_1));
  }
  pub_ = create_publisher<cuas_msgs::msg::SeekerMeasurement>("/cuas/seeker/measurement", qos);

  const double rate = std::max(10.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&MockSeekerNode::tick, this));
}

void MockSeekerNode::on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  ownship_.valid = true;
  ownship_.t_s = now().seconds();
  ownship_.state.p = {msg->state.position[0], msg->state.position[1], msg->state.position[2]};
  ownship_.state.v = {msg->state.velocity[0], msg->state.velocity[1], msg->state.velocity[2]};
  ownship_.yaw_rad = msg->yaw;
}

void MockSeekerNode::on_truth(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  cuas::KinematicState s;
  s.p = {msg->state.position[0], msg->state.position[1], msg->state.position[2]};
  s.v = {msg->state.velocity[0], msg->state.velocity[1], msg->state.velocity[2]};
  truth_ = s;
}

void MockSeekerNode::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_hatch_open_ = msg->hatch_open;
  canister_airborne_ = msg->airborne &&
                       cuas::canister_allows_seeker_lock(static_cast<cuas::CanisterPhase>(msg->phase));
}

bool MockSeekerNode::seeker_lock_allowed() const {
  if (!require_canister_launch_) {
    return true;
  }
  return cuas::canister_allows_seeker_lock(canister_hatch_open_, canister_airborne_);
}

void MockSeekerNode::tick() {
  if (!enabled_) {
    cuas_msgs::msg::SeekerMeasurement m;
    m.header.stamp = now();
    m.locked = false;
    pub_->publish(m);
    return;
  }
  const bool allow = seeker_lock_allowed();
  seeker_.set_tube_fov_clear(allow);
  auto s = seeker_.sample(now().seconds(), ownship_, truth_);
  cuas::apply_tube_fov_lock_gate(s, allow);
  cuas_msgs::msg::SeekerMeasurement m;
  m.header.stamp = now();
  m.locked = s.locked;
  m.associated = s.locked;
  m.range_m = s.range_m;
  m.range_valid = false;  // mock geometry is not a fire-range source
  m.range_to_go_s = (s.locked && s.range_m > 1.0) ? s.range_m / 15.0 : 0.0;
  m.backend = "mock";
  m.classification = static_cast<uint8_t>(get_parameter("classification").as_int());
  m.az_rad = s.az_rad;
  m.el_rad = s.el_rad;
  m.los_rate_az = s.los_rate_az;
  m.los_rate_el = s.los_rate_el;
  m.quality = s.quality;
  m.associated_track_id = s.locked ? track_id_ : 0;
  pub_->publish(m);
}

}  // namespace cuas_seeker
