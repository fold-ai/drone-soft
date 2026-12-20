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
  declare_parameter("op_in_topic", std::string("/cuas/ground/operator_command"));
  declare_parameter("op_out_topic", std::string("/cuas/radio/operator_command"));
  declare_parameter("mode_in_topic", std::string("/cuas/onboard/mission_mode"));
  declare_parameter("seeker_in_topic", std::string("/cuas/seeker/measurement"));
  declare_parameter("mode_out_topic", std::string("/cuas/radio/mission_mode"));
  declare_parameter("seeker_out_topic", std::string("/cuas/radio/seeker_measurement"));

  role_ = get_parameter("role").as_string();
  dest_host_ = get_parameter("dest_host").as_string();
  dest_port_ = static_cast<uint16_t>(get_parameter("dest_port").as_int());
  bind_port_ = static_cast<uint16_t>(get_parameter("bind_port").as_int());

  const auto qos = rclcpp::QoS(20).best_effort();
  const auto qos_rel = rclcpp::QoS(10).reliable();
  if (role_ != "rx") {
    sub_trk_ = create_subscription<cuas_msgs::msg::TrackUpdate>(
        get_parameter("in_topic").as_string(), qos,
        std::bind(&RadioBridgeNode::on_track, this, std::placeholders::_1));
    sub_op_ = create_subscription<cuas_msgs::msg::OperatorCommand>(
        get_parameter("op_in_topic").as_string(), qos_rel,
        std::bind(&RadioBridgeNode::on_operator, this, std::placeholders::_1));
    sub_mode_ = create_subscription<cuas_msgs::msg::MissionMode>(
        get_parameter("mode_in_topic").as_string(), qos_rel,
        std::bind(&RadioBridgeNode::on_mode, this, std::placeholders::_1));
    sub_seek_ = create_subscription<cuas_msgs::msg::SeekerMeasurement>(
        get_parameter("seeker_in_topic").as_string(), qos,
        std::bind(&RadioBridgeNode::on_seeker, this, std::placeholders::_1));
  }
  if (role_ != "tx") {
    pub_trk_ = create_publisher<cuas_msgs::msg::TrackUpdate>(get_parameter("out_topic").as_string(),
                                                            qos);
    pub_op_ = create_publisher<cuas_msgs::msg::OperatorCommand>(
        get_parameter("op_out_topic").as_string(), qos_rel);
    pub_mode_ = create_publisher<cuas_msgs::msg::MissionMode>(
        get_parameter("mode_out_topic").as_string(), qos_rel);
    pub_seek_ = create_publisher<cuas_msgs::msg::SeekerMeasurement>(
        get_parameter("seeker_out_topic").as_string(), qos);
  }
  fd_ = open_socket();
  if (role_ != "tx") {
    timer_ = create_wall_timer(std::chrono::milliseconds(5), std::bind(&RadioBridgeNode::poll_rx, this));
  }
  RCLCPP_INFO(get_logger(),
              "radio bridge role=%s UDP %s:%u (DDS stays on LAN; packed CUAS/CUOP/CUDL on RF)",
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

bool RadioBridgeNode::send_bytes(const void* data, size_t n) {
  if (fd_ < 0 || !data || n == 0) {
    return false;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(dest_port_);
  if (::inet_pton(AF_INET, dest_host_.c_str(), &addr.sin_addr) != 1) {
    return false;
  }
  const ssize_t sent =
      ::sendto(fd_, data, n, 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
  return sent == static_cast<ssize_t>(n);
}

void RadioBridgeNode::on_track(const cuas_msgs::msg::TrackUpdate::SharedPtr msg) {
  const auto u = cuas_onboard::from_msg(*msg);
  const auto p = pack(u);
  send_bytes(&p, sizeof(p));
}

void RadioBridgeNode::on_operator(const cuas_msgs::msg::OperatorCommand::SharedPtr msg) {
  PackedOperatorCommand p;
  p.command = msg->command;
  p.track_id = msg->track_id;
  send_bytes(&p, sizeof(p));
}

void RadioBridgeNode::on_mode(const cuas_msgs::msg::MissionMode::SharedPtr msg) {
  downlink_.mode = msg->mode;
  downlink_.track_id = msg->track_id;
  downlink_.fire_ok = msg->fire_ok ? 1 : 0;
  send_downlink();
}

void RadioBridgeNode::on_seeker(const cuas_msgs::msg::SeekerMeasurement::SharedPtr msg) {
  downlink_.locked = msg->locked ? 1 : 0;
  downlink_.lock_quality = static_cast<float>(msg->quality);
  downlink_.az_rad = static_cast<float>(msg->az_rad);
  downlink_.el_rad = static_cast<float>(msg->el_rad);
  downlink_.classification = msg->classification;
  downlink_.confirm_hits = msg->confirm_hits;
  if (msg->associated_track_id != 0) {
    downlink_.track_id = msg->associated_track_id;
  }
  send_downlink();
}

void RadioBridgeNode::send_downlink() { send_bytes(&downlink_, sizeof(downlink_)); }

void RadioBridgeNode::poll_rx() {
  if (fd_ < 0) {
    return;
  }
  uint8_t buf[512];
  sockaddr_in from{};
  socklen_t fromlen = sizeof(from);
  const ssize_t n = ::recvfrom(fd_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&from), &fromlen);
  if (n < 4) {
    return;
  }
  const uint32_t magic = peek_magic(buf, static_cast<size_t>(n));
  if (magic == kMagic && n == static_cast<ssize_t>(sizeof(PackedTrackUpdate)) && pub_trk_) {
    PackedTrackUpdate p{};
    std::memcpy(&p, buf, sizeof(p));
    cuas::TrackUpdate u;
    if (!unpack(p, &u)) {
      return;
    }
    if (have_track_seq_ && !latest_wins(last_track_seq_, u.seq)) {
      return;
    }
    have_track_seq_ = true;
    last_track_seq_ = u.seq;
    u.t_receive_s = now().seconds();
    if (u.t_sent_s > 0.0 && u.t_receive_s >= u.t_sent_s) {
      u.uplink_latency_ns = static_cast<uint64_t>((u.t_receive_s - u.t_sent_s) * 1e9);
    }
    cuas_msgs::msg::TrackUpdate m;
    m.header.stamp = now();
    m.track_id = u.track_id;
    m.seq = u.seq;
    m.t_valid = cuas_onboard::s_to_stamp(u.t_valid_s);
    m.t_sent = cuas_onboard::s_to_stamp(u.t_sent_s);
    m.t_receive = cuas_onboard::s_to_stamp(u.t_receive_s);
    m.uplink_latency_ns = u.uplink_latency_ns;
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
    m.engage_authorized = u.engage_authorized;
    pub_trk_->publish(m);
    return;
  }
  if (magic == kMagicOp && n == static_cast<ssize_t>(sizeof(PackedOperatorCommand)) && pub_op_) {
    PackedOperatorCommand p{};
    std::memcpy(&p, buf, sizeof(p));
    uint8_t command = 0;
    uint64_t track_id = 0;
    if (!unpack_op(p, &command, &track_id)) {
      return;
    }
    cuas_msgs::msg::OperatorCommand m;
    m.header.stamp = now();
    m.command = command;
    m.track_id = track_id;
    m.note = "rf";
    pub_op_->publish(m);
    return;
  }
  if (magic == kMagicDownlink && n == static_cast<ssize_t>(sizeof(PackedDownlink))) {
    PackedDownlink p{};
    std::memcpy(&p, buf, sizeof(p));
    if (!unpack_downlink(p)) {
      return;
    }
    if (pub_mode_) {
      cuas_msgs::msg::MissionMode m;
      m.header.stamp = now();
      m.mode = p.mode;
      m.track_id = p.track_id;
      m.fire_ok = p.fire_ok != 0;
      m.reason = "rf downlink";
      pub_mode_->publish(m);
    }
    if (pub_seek_) {
      cuas_msgs::msg::SeekerMeasurement s;
      s.header.stamp = now();
      s.locked = p.locked != 0;
      s.associated = p.locked != 0;
      s.quality = p.lock_quality;
      s.az_rad = p.az_rad;
      s.el_rad = p.el_rad;
      s.classification = p.classification;
      s.confirm_hits = p.confirm_hits;
      s.associated_track_id = p.track_id;
      s.backend = "rf";
      pub_seek_->publish(s);
    }
  }
}

}  // namespace cuas_radio
