#pragma once

#include "cuas_radio/packed_command.hpp"
#include "cuas_radio/packed_track.hpp"

#include "cuas_msgs/msg/mission_mode.hpp"
#include "cuas_msgs/msg/operator_command.hpp"
#include "cuas_msgs/msg/seeker_measurement.hpp"
#include "cuas_msgs/msg/track_update.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <string>

namespace cuas_radio {

/// Ground LAN: ROS 2. RF hop: packed UDP datagrams. No DDS discovery over the radio.
class RadioBridgeNode : public rclcpp::Node {
 public:
  explicit RadioBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~RadioBridgeNode() override;

 private:
  void on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg);
  void on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg);
  void on_mode(const cuas_msgs::msg::MissionMode::SharedPtr msg);
  void on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg);
  void poll_rx();
  bool send_bytes(const void* data, size_t n);
  int open_socket();
  void send_downlink();

  std::string role_;
  std::string dest_host_;
  uint16_t dest_port_ = kUdpPort;
  uint16_t bind_port_ = kUdpPort;
  int fd_ = -1;
  uint32_t last_track_seq_ = 0;
  bool have_track_seq_ = false;
  PackedDownlink downlink_{};

  rclcpp::Subscription<cuas_msgs::msg::TrackUpdate>::SharedPtr sub_trk_;
  rclcpp::Subscription<cuas_msgs::msg::OperatorCommand>::SharedPtr sub_op_;
  rclcpp::Subscription<cuas_msgs::msg::MissionMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<cuas_msgs::msg::SeekerMeasurement>::SharedPtr sub_seek_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_trk_;
  rclcpp::Publisher<cuas_msgs::msg::OperatorCommand>::SharedPtr pub_op_;
  rclcpp::Publisher<cuas_msgs::msg::MissionMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<cuas_msgs::msg::SeekerMeasurement>::SharedPtr pub_seek_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_radio
