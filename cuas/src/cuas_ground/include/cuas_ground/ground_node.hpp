#pragma once

#include "cuas_core/kinematics.hpp"
#include "cuas_core/types.hpp"
#include "cuas_ground/radar_ingest.hpp"
#include "cuas_ground/sil_radar.hpp"

#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/ownship_state.hpp"
#include "cuas_msgs/msg/safety_inhibits.hpp"
#include "cuas_msgs/msg/target_designation.hpp"
#include "cuas_msgs/msg/track_update.hpp"
#include "cuas_msgs/srv/designate_target.hpp"
#include "cuas_msgs/srv/request_arm_takeoff.hpp"

#include <rclcpp/rclcpp.hpp>

#include <string>

namespace cuas_ground {

class GroundNode : public rclcpp::Node {
 public:
  explicit GroundNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~GroundNode() override;

 private:
  void on_designate(const std::shared_ptr<cuas_msgs::srv::DesignateTarget::Request> req,
                    std::shared_ptr<cuas_msgs::srv::DesignateTarget::Response> res);
  void tick();
  void maybe_auto();
  cuas_msgs::msg::TrackUpdate make_track(double t_now) const;
  cuas_msgs::msg::TrackUpdate to_ros_track(const cuas::TrackUpdate& u, uint32_t plot_seq) const;
  void publish_sil_radar(double t_now, double dt);
  void drain_udp(double t_now);
  void open_udp(uint16_t port);

  uint64_t track_id_{42};
  uint32_t seq_{0};
  uint32_t bird_seq_{0};
  uint32_t designation_seq_{0};
  bool designated_{false};
  bool publish_tracks_{true};
  bool auto_designate_{false};
  bool auto_arm_{false};
  bool arm_sent_{false};
  double dropout_after_s_{0.0};
  double dropout_restore_after_s_{0.0};
  double abort_after_s_{0.0};
  double target_yaw_rate_rps_{0.0};
  uint8_t classification_{1};
  double start_s_{0.0};
  bool start_set_{false};
  bool abort_sent_{false};
  cuas::KinematicState target_{};
  cuas::KinematicState bird_{};
  int time_sync_quality_{3};
  std::string ingest_mode_{"synthetic"};
  bool inject_bird_{false};
  int udp_sock_{-1};
  IngestConfig ingest_cfg_{};
  SilRadar sil_{};

  rclcpp::Publisher<cuas_msgs::msg::TargetDesignation>::SharedPtr pub_des_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_trk_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_radar_;
  rclcpp::Publisher<cuas_msgs::msg::OperatorCommand>::SharedPtr pub_op_;
  rclcpp::Publisher<cuas_msgs::msg::SafetyInhibits>::SharedPtr pub_inh_;
  rclcpp::Publisher<cuas_msgs::msg::OwnshipState>::SharedPtr pub_truth_;
  rclcpp::Service<cuas_msgs::srv::DesignateTarget>::SharedPtr srv_des_;
  rclcpp::Client<cuas_msgs::srv::RequestArmTakeoff>::SharedPtr cli_arm_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_ground
