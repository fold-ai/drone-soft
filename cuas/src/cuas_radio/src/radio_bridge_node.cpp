#include "cuas_radio/radio_bridge_node.hpp"

#include "cuas_onboard/conversions.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>

namespace cuas_radio {

RadioBridgeNode::RadioBridgeNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("radio_bridge", options) {
  declare_parameter("role", std::string("loopback"));  // tx | rx | loopback
  declare_parameter("dest_host", std::string("127.0.0.1"));
  declare_parameter("dest_port", static_cast<int>(kUdpPort));
  declare_parameter("bind_port", static_cast<int>(kUdpPort));
  declare_parameter("in_topic", std::string("/cuas/ground/track_update"));
  declare_parameter("out_topic", std::string("/cuas/radio/track_update"));

  role_ = get_parameter("role").as_string();
  dest_host_ = get_parameter("dest_host").as_string();
  dest_port_ = static_cast<uint16_t>(get_parameter("dest_port").as_int());
  bind_port_ = static_cast<uint16_t>(get_parameter("bind_port").as_int());

  const auto qos = rclcpp::QoS(20).best_effort();
  if (role_ != "rx") {
    sub_ = create_subscription<cuas_msgs::msg::TrackUpdate>(
        get_parameter("in_topic").as_string(), qos,
        std::bind(&RadioBridgeNode::on_track, this, std::placeholders::_1));
  }
  if (role_ != "tx") {
    pub_ = create_publisher<cuas_msgs::msg::TrackUpdate>(get_parameter("out_topic").as_string(), qos);
  }
  fd_ = open_socket();
  if (role_ != "tx") {
    timer_ = create_wall_timer(std::chrono::milliseconds(5), std::bind(&RadioBridgeNode::poll_rx, this));
  }
  RCLCPP_INFO(get_logger(),
              "radio bridge role=%s UDP %s:%u (DDS stays on LAN; this datagram is the 10 km hop)",
              role_.c_str(), dest_host_.c_str(), dest_port_);
}

RadioBridgeNode::~RadioBridgeNode() {
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

int RadioBridgeNode::open_socket() {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    RCLCPP_ERROR(get_logger(), "UDP socket failed");
    return -1;
  }
  const int yes = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  const int flags = ::fcntl(fd, F_GETFL, 0);
  ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  if (role_ != "tx") {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(bind_port_);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "UDP bind %u failed", bind_port_);
    }
  }
  return fd;
}

bool RadioBridgeNode::send_datagram(const PackedTrackUpdate& p) {
  if (fd_ < 0) {
    return false;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(dest_port_);
  if (::inet_pton(AF_INET, dest_host_.c_str(), &addr.sin_addr) != 1) {
    return false;
  }
  const ssize_t n =
      ::sendto(fd_, &p, sizeof(p), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
  return n == static_cast<ssize_t>(sizeof(p));
}

void RadioBridgeNode::on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg) {
  const auto u = cuas_onboard::from_msg(*msg);
  send_datagram(pack(u));
}

void RadioBridgeNode::poll_rx() {
  if (fd_ < 0 || !pub_) {
    return;
  }
  PackedTrackUpdate p{};
  sockaddr_in from{};
  socklen_t fromlen = sizeof(from);
  const ssize_t n =
      ::recvfrom(fd_, &p, sizeof(p), 0, reinterpret_cast<sockaddr*>(&from), &fromlen);
  if (n != static_cast<ssize_t>(sizeof(p))) {
    return;
  }
  cuas::TrackUpdate u;
  if (!unpack(p, &u)) {
    return;
  }
  cuas_msgs::msg::TrackUpdate m;
  m.header.stamp = now();
  m.track_id = u.track_id;
  m.seq = u.seq;
  m.t_valid = cuas_onboard::s_to_stamp(u.t_valid_s);
  m.t_sent = cuas_onboard::s_to_stamp(u.t_sent_s);
  m.state.position = {u.state.p.x(), u.state.p.y(), u.state.p.z()};
  m.state.velocity = {u.state.v.x(), u.state.v.y(), u.state.v.z()};
  m.state.acceleration = {u.state.a.x(), u.state.a.y(), u.state.a.z()};
  m.state.acceleration_valid = u.state.accel_valid;
  m.covariance = cuas_onboard::cov_to_array(u.covariance);
  m.quality = static_cast<uint8_t>(u.quality);
  m.classification = static_cast<uint8_t>(u.classification);
  m.snr_db = u.snr_db;
  m.age_since_plot_s = u.age_since_plot_s;
  m.time_sync_quality = u.time_sync_quality;
  pub_->publish(m);
}

}  // namespace cuas_radio
