#include "cuas_onboard/onboard_node.hpp"

#include "cuas_core/kinematics.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <string_view>

namespace cuas_onboard {

OnboardNode::OnboardNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("onboard_node", options), mode_machine_(mode_cfg_) {
  declare_parameter("rate_hz", 50.0);
  declare_parameter("uplink_stale_s", 0.25);
  declare_parameter("t_coast_s", 1.5);
  declare_parameter("r_seeker_m", 400.0);
  declare_parameter("r_engage_m", 25.0);
  declare_parameter("r_eff_m", 8.0);
  declare_parameter("nav_constant", 4.0);
  declare_parameter("v_min_mps", cuas::kInterceptorVMinMps);
  declare_parameter("v_max_mps", cuas::kInterceptorVMaxMps);
  declare_parameter("target_v_max_mps", cuas::kTargetVMaxMps);
  declare_parameter("a_max_mps2", 25.0);
  declare_parameter("geofence_radius_m", 2000.0);
  declare_parameter("use_apn", true);
  declare_parameter("hitl_required_for_fire", true);
  declare_parameter("r_seeker_lock_m", 400.0);
  declare_parameter("r_seeker_min_m", 25.0);
  declare_parameter("t_coast_seeker_hold_s", 0.40);
  declare_parameter("t_coast_seeker_fallback_s", 0.80);
  declare_parameter("t_acq_window_s", 2.0);
  declare_parameter("min_seeker_quality", 0.55);
  declare_parameter("he_max_rad", 0.15);
  declare_parameter("closing_mps_min", 2.0);
  declare_parameter("fov_az_rad", 1.745);  // strapdown 90–120° MVP (~100°)
  declare_parameter("fov_el_rad", 1.22);
  declare_parameter("fov_width", 640);
  declare_parameter("fov_height", 480);
  declare_parameter("recapture_k_slew_mps2", 12.0);
  declare_parameter("recapture_a_max_mps2", 12.0);
  declare_parameter("t_seeker_coast_s", 0.40);
  declare_parameter("require_canister_launch", false);

  mode_cfg_.uplink_stale_s = get_parameter("uplink_stale_s").as_double();
  mode_cfg_.t_coast_s = get_parameter("t_coast_s").as_double();
  mode_cfg_.r_seeker_m = get_parameter("r_seeker_m").as_double();
  mode_cfg_.r_seeker_lock_m = get_parameter("r_seeker_lock_m").as_double();
  mode_cfg_.r_seeker_min_m = get_parameter("r_seeker_min_m").as_double();
  mode_cfg_.r_engage_m = get_parameter("r_engage_m").as_double();
  mode_cfg_.r_eff_m = get_parameter("r_eff_m").as_double();
  mode_cfg_.t_coast_seeker_hold_s = get_parameter("t_coast_seeker_hold_s").as_double();
  mode_cfg_.t_coast_seeker_fallback_s = get_parameter("t_coast_seeker_fallback_s").as_double();
  mode_cfg_.t_acq_window_s = get_parameter("t_acq_window_s").as_double();
  mode_cfg_.min_seeker_quality = get_parameter("min_seeker_quality").as_double();
  mode_machine_ = cuas::ModeMachine(mode_cfg_);
  gates_.r_seeker_lock_m = mode_cfg_.r_seeker_lock_m;
  gates_.r_seeker_min_m = mode_cfg_.r_seeker_min_m;
  gates_.he_max_rad = get_parameter("he_max_rad").as_double();
  gates_.closing_mps_min = get_parameter("closing_mps_min").as_double();

  gcfg_.nav_constant = get_parameter("nav_constant").as_double();
  gcfg_.v_min_mps = get_parameter("v_min_mps").as_double();
  gcfg_.v_max_mps = get_parameter("v_max_mps").as_double();
  gcfg_.target_v_max_mps = get_parameter("target_v_max_mps").as_double();
  gcfg_.a_max_mps2 = get_parameter("a_max_mps2").as_double();
  gcfg_.r_eff_m = mode_cfg_.r_eff_m;
  gcfg_.r_engage_m = mode_cfg_.r_engage_m;
  gcfg_.r_seeker_m = mode_cfg_.r_seeker_m;
  gcfg_.fence_radius_m = get_parameter("geofence_radius_m").as_double();
  gcfg_.use_apn = get_parameter("use_apn").as_bool();

  recap_cfg_.fov_az_rad = get_parameter("fov_az_rad").as_double();
  recap_cfg_.fov_el_rad = get_parameter("fov_el_rad").as_double();
  recap_cfg_.cam = cuas::CameraModel::from_fov(get_parameter("fov_width").as_int(),
                                              get_parameter("fov_height").as_int(),
                                              recap_cfg_.fov_az_rad, recap_cfg_.fov_el_rad);
  recap_cfg_.k_slew_mps2 = get_parameter("recapture_k_slew_mps2").as_double();
  recap_cfg_.a_slew_max_mps2 = get_parameter("recapture_a_max_mps2").as_double();
  recap_cfg_.t_seeker_coast_s = get_parameter("t_seeker_coast_s").as_double();
  require_canister_launch_ = get_parameter("require_canister_launch").as_bool();
  canister_airborne_ = !require_canister_launch_;

  cuas::GeofenceConfig fc;
  fc.radius_h_m = get_parameter("geofence_radius_m").as_double();
  geofence_ = cuas::Geofence(fc);

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort();
  const auto qos_rel = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  const auto qos_des = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

  sub_des_ = create_subscription<cuas_msgs::msg::TargetDesignation>(
      "/cuas/ground/target_designation", qos_des,
      std::bind(&OnboardNode::on_designation, this, std::placeholders::_1));
  sub_trk_ = create_subscription<cuas_msgs::msg::TrackUpdate>(
      "/cuas/ground/track_update", qos, std::bind(&OnboardNode::on_track, this, std::placeholders::_1));
  sub_seek_ = create_subscription<cuas_msgs::msg::SeekerMeasurement>(
      "/cuas/seeker/measurement", qos, std::bind(&OnboardNode::on_seeker, this, std::placeholders::_1));
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&OnboardNode::on_ownship, this, std::placeholders::_1));
  sub_inh_ = create_subscription<cuas_msgs::msg::SafetyInhibits>(
      "/cuas/ground/safety_inhibits", qos_rel,
      std::bind(&OnboardNode::on_inhibits, this, std::placeholders::_1));
  sub_op_ = create_subscription<cuas_msgs::msg::OperatorCommand>(
      "/cuas/ground/operator_command", qos_rel,
      std::bind(&OnboardNode::on_operator, this, std::placeholders::_1));
  if (require_canister_launch_) {
    const auto qos_can = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_can,
        std::bind(&OnboardNode::on_canister, this, std::placeholders::_1));
  }

  pub_fused_ = create_publisher<cuas_msgs::msg::FusedTrack>("/cuas/onboard/fused_track", qos);
  pub_mode_ = create_publisher<cuas_msgs::msg::MissionMode>("/cuas/onboard/mission_mode", qos_rel);
  pub_sp_ = create_publisher<cuas_msgs::msg::OffboardSetpoint>("/cuas/onboard/offboard_setpoint", qos);
  pub_eff_ = create_publisher<cuas_msgs::msg::EffectorCommand>("/cuas/onboard/effector_command", qos_rel);

  srv_arm_ = create_service<cuas_msgs::srv::RequestArmTakeoff>(
      "/cuas/onboard/request_arm_takeoff",
      std::bind(&OnboardNode::on_arm, this, std::placeholders::_1, std::placeholders::_2));

  const double rate = std::max(10.0, get_parameter("rate_hz").as_double());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                             std::bind(&OnboardNode::tick, this));
}

void OnboardNode::on_designation(const cuas_msgs::msg::TargetDesignation::SharedPtr msg) {
  designation_ = from_msg(*msg);
  fusion_.set_designation(*designation_);
  RCLCPP_INFO(get_logger(), "latched designation track_id=%lu seq=%u",
              static_cast<unsigned long>(designation_->track_id), designation_->designation_seq);
}

void OnboardNode::on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg) {
  auto u = from_msg(*msg);
  const double t_recv = now().seconds();
  if (fusion_.ingest_uplink(u, t_recv)) {
    RCLCPP_DEBUG(get_logger(), "uplink seq=%u latency_ns=%lu", u.seq,
                 static_cast<unsigned long>(fusion_.last_uplink().uplink_latency_ns));
  }
}

void OnboardNode::on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg) {
  seeker_ = from_msg(*msg);
  const bool allow = !require_canister_launch_ || canister_airborne_;
  cuas::apply_tube_fov_lock_gate(seeker_, allow);
  fusion_.ingest_seeker(seeker_);
  const uint64_t des_id = designation_ ? designation_->track_id : 0;
  if (allow && cuas::latch_last_seeker(seeker_, des_id, &last_good_seeker_)) {
    have_last_good_seeker_ = true;
  }
}

void OnboardNode::on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  ownship_ = from_msg(*msg);
}

void OnboardNode::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_airborne_ = msg->airborne && msg->hatch_open &&
                       cuas::canister_allows_seeker_lock(static_cast<cuas::CanisterPhase>(msg->phase));
}

void OnboardNode::on_inhibits(const cuas_msgs::msg::SafetyInhibits::SharedPtr msg) {
  inhibit_people_ = msg->inhibit_people;
  inhibit_ground_ = msg->inhibit_ground;
}

void OnboardNode::on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg) {
  switch (msg->command) {
    case 3:
      operator_abort_ = true;
      break;
    case 4:
      operator_inhibit_ = true;
      break;
    case 5:
      operator_inhibit_ = false;
      break;
    case 6:
      operator_fire_ = true;
      break;
    case 9:
      mode_machine_.reset();
      fusion_.reset();
      designation_.reset();
      arm_granted_ = false;
      operator_abort_ = false;
      operator_inhibit_ = false;
      operator_fire_ = false;
      have_last_good_seeker_ = false;
      last_mode_ = {};
      RCLCPP_INFO(get_logger(), "SIL reset: mode IDLE");
      break;
    default:
      break;
  }
}

void OnboardNode::on_arm(const std::shared_ptr<cuas_msgs::srv::RequestArmTakeoff::Request> req,
                        std::shared_ptr<cuas_msgs::srv::RequestArmTakeoff::Response> res) {
  const auto decision = cuas::evaluate_arm(designation_, req->track_id);
  res->accepted = decision.accepted;
  res->reason = decision.reason;
  res->mode = static_cast<uint8_t>(mode_machine_.mode());
  if (decision.accepted) {
    arm_granted_ = true;
    RCLCPP_INFO(get_logger(), "arm/takeoff accepted for track %lu",
                static_cast<unsigned long>(designation_->track_id));
  } else {
    RCLCPP_WARN(get_logger(), "arm/takeoff rejected: %s", decision.reason.c_str());
  }
}

void OnboardNode::tick() {
  const double t = now().seconds();
  const bool des_ok = designation_ && cuas::designation_valid(*designation_);
  const auto fused = fusion_.update(t, ownship_, last_mode_.mode);

  cuas::ModeInput in;
  in.t_s = t;
  in.has_valid_designation = des_ok;
  in.arm_takeoff_granted = arm_granted_;
  in.uplink_fresh = fusion_.uplink_fresh(t, mode_cfg_.uplink_stale_s);
  const uint64_t des_id = designation_ ? designation_->track_id : 0;
  in.seeker_lock = seeker_.locked && seeker_.associated && seeker_.associated_track_id == des_id &&
                   des_id != 0 && !seeker_.ambiguous;
  in.seeker_range_m = seeker_.range_valid ? seeker_.range_m : fused.range_m;
  in.seeker_quality = seeker_.quality;
  in.geofence_ok = !ownship_.valid || geofence_.contains(ownship_.state.p);
  cuas::InterceptSolution lead;
  if (fused.valid && ownship_.valid) {
    auto ib = cuas::intercept_bounds_from(gcfg_);
    ib.fence_origin_ned = geofence_.config().origin_ned;
    ib.fence_radius_m = geofence_.config().radius_h_m;
    lead = cuas::solve_lead_intercept(ownship_.state.p, fused.state.p, fused.state.v, ib);
  }
  const bool have_lead = fused.valid && ownship_.valid;
  in.intercept_feasible = !have_lead || lead.feasible;
  in.intercept_in_fence =
      !have_lead || lead.feasible ||
      (lead.reason != nullptr && std::string_view(lead.reason) != "outside geofence");
  in.class_person = seeker_.classification == cuas::Classification::Person;
  in.class_bird = seeker_.classification == cuas::Classification::Bird;
  in.class_uas = !in.class_person && !in.class_bird;
  in.seeker_ambiguous = seeker_.ambiguous;
  in.canister_required = require_canister_launch_;
  in.canister_airborne = canister_airborne_;
  in.inhibit_people = inhibit_people_ || in.class_person;
  in.inhibit_ground = inhibit_ground_;
  in.operator_abort = operator_abort_;
  in.operator_inhibit = operator_inhibit_;
  in.predicted_miss_inside_envelope = fused.valid && fused.predicted_miss_m <= gcfg_.r_eff_m;
  in.range_m = fused.range_m;
  in.capture_ok = cuas::pn_capture_ok(ownship_, fused, gates_);
  in.fusion_ok = fused.valid && fused.quality_ok;

  // Fix: in.arm_takeoff_granted is set in on_arm via a member. See armed_latch_ below.
  last_mode_ = mode_machine_.step(in);

  auto mode_msg = cuas_msgs::msg::MissionMode();
  mode_msg.header.stamp = now();
  mode_msg.mode = static_cast<uint8_t>(last_mode_.mode);
  mode_msg.reason = last_mode_.reason;
  mode_msg.track_id = fusion_.track_id();
  mode_msg.offboard_enabled = last_mode_.allow_offboard;
  mode_msg.effector_arm = last_mode_.arm_effector;
  mode_msg.fire_ok = last_mode_.fire_ok;
  pub_mode_->publish(mode_msg);

  if (fused.valid) {
    cuas_msgs::msg::FusedTrack ft;
    ft.header.stamp = now();
    ft.track_id = fused.track_id;
    ft.frame = 0;
    ft.state = to_msg(fused.state);
    ft.covariance = cov_to_array(fused.covariance);
    ft.source = static_cast<uint8_t>(fused.source);
    ft.time_to_go_s = fused.t_go_s;
    ft.predicted_miss_m = fused.predicted_miss_m;
    ft.range_m = fused.range_m;
    ft.t_valid = s_to_stamp(fused.t_s);
    ft.quality = fused.quality;
    ft.nis_seeker = fused.nis_seeker;
    ft.nis_uplink = fused.nis_uplink;
    ft.fusion_method = static_cast<uint8_t>(fused.method);
    ft.quality_ok = fused.quality_ok;
    pub_fused_->publish(ft);
  }

  cuas::GuidanceCommand cmd;
  if (last_mode_.allow_offboard && ownship_.valid) {
    if (last_mode_.rtb) {
      cmd = cuas::rtb_command(ownship_, cuas::Vec3::Zero(), gcfg_);
    } else if (last_mode_.mode == cuas::Mode::Designated) {
      cmd = cuas::hover_at(ownship_, {0.0, 0.0, gcfg_.cruise_alt_down_m}, gcfg_);
    } else {
      const bool recapturing = last_mode_.mode == cuas::Mode::Reacquire ||
                               last_mode_.mode == cuas::Mode::CoastSeeker || !seeker_.locked;
      const cuas::SeekerMeasurement* sk = nullptr;
      if (recapturing && have_last_good_seeker_) {
        sk = &last_good_seeker_;
      } else if (seeker_.locked || seeker_.associated) {
        sk = &seeker_;
      }
      cmd = cuas::compute_guidance(ownship_, fused, gcfg_, last_mode_.mode, sk);
    }
    const bool intercepting = !last_mode_.rtb && last_mode_.mode != cuas::Mode::Designated &&
                              last_mode_.mode != cuas::Mode::Idle;
    if (intercepting) {
      cuas::RecaptureInput rin;
      rin.t_now_s = t;
      rin.own = ownship_;
      rin.designated_track_id = des_id;
      if (have_last_good_seeker_) {
        rin.last_seeker = &last_good_seeker_;
      }
      if (fusion_.have_uplink()) {
        rin.uplink = &fusion_.last_uplink();
      }
      const auto recap = cuas::compute_fov_recapture(rin, recap_cfg_);
      if (recap.needed) {
        cmd = cuas::apply_fov_recapture(cmd, recap, gcfg_);
      }
    }
  }

  if (cmd.valid) {
    cuas_msgs::msg::OffboardSetpoint sp;
    sp.header.stamp = now();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    sp.position_valid = cmd.position_valid;
    sp.velocity_valid = cmd.velocity_valid;
    sp.acceleration_valid = cmd.acceleration_valid;
    sp.position = {cmd.position_valid ? cmd.pos_ned.x() : nan,
                   cmd.position_valid ? cmd.pos_ned.y() : nan,
                   cmd.position_valid ? cmd.pos_ned.z() : nan};
    sp.velocity = {cmd.velocity_valid ? cmd.vel_ned.x() : nan,
                   cmd.velocity_valid ? cmd.vel_ned.y() : nan,
                   cmd.velocity_valid ? cmd.vel_ned.z() : nan};
    sp.acceleration = {cmd.accel_ned.x(), cmd.accel_ned.y(), cmd.accel_ned.z()};
    sp.yaw = cmd.yaw_rad;
    sp.yawspeed = cmd.yaw_rate_rps;
    sp.frame = 0;
    pub_sp_->publish(sp);
  }

  const bool hitl = get_parameter("hitl_required_for_fire").as_bool();
  const bool flight_gate = last_mode_.fire_ok && in.geofence_ok && in.intercept_in_fence;
  const bool effector_gate = !in.class_person && !in.class_bird && !in.inhibit_people &&
                             !in.inhibit_ground && !last_mode_.abort_effector;
  cuas_msgs::msg::EffectorCommand eff;
  eff.header.stamp = now();
  eff.arm = last_mode_.arm_effector && effector_gate;
  eff.abort = last_mode_.abort_effector;
  eff.inhibit_people = in.inhibit_people;
  eff.inhibit_ground = inhibit_ground_;
  eff.inhibit_crowd = false;
  eff.range_to_target = fused.range_m;  // fused uplink range, never monocular
  eff.fire = flight_gate && effector_gate && (!hitl || operator_fire_);
  pub_eff_->publish(eff);
}

}  // namespace cuas_onboard
