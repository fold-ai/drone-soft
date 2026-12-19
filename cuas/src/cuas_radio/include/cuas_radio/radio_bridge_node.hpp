#pragma once

#include "cuas_radio/packed_track.hpp"

#include "cuas_msgs/msg/track_update.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <string>

namespace cuas_radio {

/// Ground LAN: ROS 2 TrackUpdate. RF hop: one packed UDP datagram, no DDS.
class RadioBridgeNode : public rclcpp::Node {
 public:
  explicit RadioBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~RadioBridgeNode() override;

 private:
  void on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg);
  void poll_rx();
  bool send_datagram(const PackedTrackUpdate& p);
  int open_socket();

  std::string role_;
  std::string dest_host_;
  uint16_t dest_port_ = kUdpPort;
  uint16_t bind_port_ = kUdpPort;
  int fd_ = -1;

  rclcpp::Subscription<cuas_msgs::msg::TrackUpdate>::SharedPtr sub_;
  rclcpp::Publisher<cuas_msgs::msg::TrackUpdate>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cuas_radio
