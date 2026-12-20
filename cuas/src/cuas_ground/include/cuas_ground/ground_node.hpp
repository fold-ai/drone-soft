#pragma once

#include "cuas_ground/cop_api.hpp"
#include "cuas_ground/radar_source.hpp"
#include "cuas_ground/station.hpp"

#include "cuas_msgs/msg/canister_status.hpp"
#include "cuas_msgs/msg/ground_station_status.hpp"
#include "cuas_msgs/msg/mission_mode.hpp"
#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/radar_track_array.hpp"
#include "cuas_msgs/msg/safety_inhibits.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/msg/track_update.hpp"
#include "cuas_msgs/srv/abort_engage.hpp"
#include "cuas_msgs/srv/designate_target.hpp"
#include "cuas_msgs/srv/request_arm_takeoff.hpp"
#include "cuas_msgs/srv/set_operator_class.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace cuas_ground {

class GroundNode : public rclcpp::Node {
 public:
  explicit GroundNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~GroundNode() override;

 private:
  void on_designate(const std::shared_ptr<cuas_msgs::srv::DesignateTarget::Request> req,
                    std::shared_ptr<cuas_msgs::srv::DesignateTarget::Response> res);
  void on_abort(const std::shared_ptr<cuas_msgs::srv::AbortEngage::Request> req,
                std::shared_ptr<cuas_msgs::srv::AbortEngage::Response> res);
  void on_classify(const std::shared_ptr<cuas_msgs::srv::SetOperatorClass::Request> req,
                   std::shared_ptr<cuas_msgs::srv::SetOperatorClass::Response> res);
  void on_operator_topic(const cuas_msgs::msg::OperatorCommand::SharedPtr msg);
  void on_air_mode(const cuas_msgs::msg::MissionMode::SharedPtr msg);
  void on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg);
  void on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg);
  void on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg);
  void tick();
  void maybe_auto();
  void publish_designation(const cuas::Designation& d);
  void publish_hitl_outputs();
  void poll_http();
  int open_http();
  bool handle_http(int fd);
  CopLive cop_live() const;
  void broadcast_ws();

  GroundStation station_;
  std::unique_ptr<RadarSource> radar_;
  std::mutex mu_;

  bool auto_designate_{false};
  bool auto_arm_{false};
  bool auto_deadman_{false};
  bool arm_sent_{false};
  bool publish_tracks_{true};
  double dropout_after_s_{0.0};
  double dropout_restore_after_s_{0.0};
  double abort_after_s_{0.0};
  double start_s_{0.0};
  bool start_set_{false};
  bool abort_sent_{false};
  uint64_t sil_track_id_{42};
  int http_fd_{-1};
  uint16_t http_port_{0};
  std::string http_bind_{"127.0.0.1"};
  std::vector<int> ws_fds_;

  uint8_t air_mode_{0};
  std::string air_mode_name_{"IDLE"};
  float lock_quality_{0.f};
  bool seeker_locked_{false};
  uint64_t seeker_track_id_{0};
  float seeker_az_{0.f};
  float seeker_el_{0.f};
  bool effector_arm_{false};
  bool fire_ok_{false};
  bool ownship_valid_{false};
  double own_n_{0.0};
  double own_e_{0.0};
  double own_d_{-2.0};
  double own_vn_{0.0};
  double own_ve_{0.0};
  double own_vd_{0.0};
  double own_yaw_{0.0};
  double site_lat_{41.3915};
  double site_lon_{-74.6872};
  double site_ring_m_{2000.0};
  std::string site_name_{"SITE-1"};
  uint8_t canister_phase_{0};
  std::string canister_phase_name_{"STOWED"};
  bool canister_gps_ok_{false};
  bool canister_att_ok_{false};
  bool canister_hatch_open_{false};
  bool canister_airborne_{false};
  std::string canister_reason_;

  rclcpp::Publisher<cuas_msgs::msg::TargetDesignation>::SharedPtr pub_des_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_trk_;
  rclcpp::Publisher<cuas_msgs::msg::OperatorCommand>::SharedPtr pub_op_;
  rclcpp::Publisher<cuas_msgs::msg::SafetyInhibits>::SharedPtr pub_inh_;
  rclcpp::Publisher<cuas_msgs::msg::OwnshipState>::SharedPtr pub_truth_;
  rclcpp::Publisher<cuas_msgs::msg::RadarTrackArray>::SharedPtr pub_list_;
  rclcpp::Publisher<cuas_msgs::msg::GroundStationStatus>::SharedPtr pub_status_;
  rclcpp::Service<cuas_msgs::srv::DesignateTarget>::SharedPtr srv_des_;
  rclcpp::Service<cuas_msgs::srv::AbortEngage>::SharedPtr srv_abort_;
  rclcpp::Service<cuas_msgs::srv::SetOperatorClass>::SharedPtr srv_class_;
  rclcpp::Client<cuas_msgs::srv::RequestArmTakeoff>::SharedPtr cli_arm_;
  rclcpp::Subscription<cuas_msgs::msg::OperatorCommand>::SharedPtr sub_op_;
  rclcpp::Subscription<cuas_msgs::msg::MissionMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<cuas_msgs::msg::SeekerMeasurement>::SharedPtr sub_seek_;
  rclcpp::Subscription<cuas_msgs::msg::OwnshipState>::SharedPtr sub_own_;
  rclcpp::Subscription<cuas_msgs::msg::CanisterStatus>::SharedPtr sub_can_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace cuas_ground
