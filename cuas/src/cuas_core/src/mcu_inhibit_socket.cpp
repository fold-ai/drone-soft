#include "cuas_core/mcu_inhibit_socket.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace cuas {
namespace {

void set_nonblock(int fd) {
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags >= 0) {
    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }
}

void close_fd(int* fd) {
  if (fd && *fd >= 0) {
    ::close(*fd);
    *fd = -1;
  }
}

bool fill_unix_addr(sockaddr_un* addr, const std::string& path) {
  if (!addr || path.empty() || path.size() >= sizeof(addr->sun_path)) {
    return false;
  }
  std::memset(addr, 0, sizeof(*addr));
  addr->sun_family = AF_UNIX;
  std::memcpy(addr->sun_path, path.c_str(), path.size());
  return true;
}

}  // namespace

bool McuInhibitSocketServer::listen(const std::string& path) {
  close();
  if (path.empty()) {
    return false;
  }
  ::unlink(path.c_str());
  listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    return false;
  }
  sockaddr_un addr{};
  if (!fill_unix_addr(&addr, path)) {
    close();
    return false;
  }
  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    close();
    return false;
  }
  if (::listen(listen_fd_, 1) < 0) {
    close();
    ::unlink(path.c_str());
    return false;
  }
  set_nonblock(listen_fd_);
  path_ = path;
  return true;
}

void McuInhibitSocketServer::close() {
  close_fd(&client_fd_);
  close_fd(&listen_fd_);
  if (!path_.empty()) {
    ::unlink(path_.c_str());
    path_.clear();
  }
}

void McuInhibitSocketServer::accept_pending() {
  if (listen_fd_ < 0 || client_fd_ >= 0) {
    return;
  }
  const int fd = ::accept(listen_fd_, nullptr, nullptr);
  if (fd < 0) {
    return;
  }
  set_nonblock(fd);
  client_fd_ = fd;
}

bool McuInhibitSocketServer::send_status(const PackedMcuStatus& st) {
  accept_pending();
  if (client_fd_ < 0) {
    return false;
  }
  const ssize_t n = ::send(client_fd_, &st, sizeof(st), MSG_NOSIGNAL);
  if (n != static_cast<ssize_t>(sizeof(st))) {
    close_fd(&client_fd_);
    return false;
  }
  return true;
}

bool McuInhibitSocketClient::connect(const std::string& path) {
  close();
  if (path.empty()) {
    last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
    return false;
  }
  fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd_ < 0) {
    last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
    return false;
  }
  sockaddr_un addr{};
  if (!fill_unix_addr(&addr, path)) {
    close();
    return false;
  }
  if (::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    close();
    last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
    return false;
  }
  set_nonblock(fd_);
  return true;
}

void McuInhibitSocketClient::close() {
  close_fd(&fd_);
  have_frame_ = false;
  last_t_s_ = -1.0;
  partial_n_ = 0;
  last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
}

bool McuInhibitSocketClient::recv_latest() {
  if (fd_ < 0) {
    last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
    return false;
  }
  bool got = false;
  for (;;) {
    uint8_t buf[sizeof(PackedMcuStatus)];
    const size_t need = sizeof(PackedMcuStatus) - partial_n_;
    const ssize_t n = ::recv(fd_, buf, need, 0);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      close();
      last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
      return got;
    }
    if (n == 0) {
      close();
      last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::Disconnected);
      return got;
    }
    if (partial_n_ + static_cast<size_t>(n) > sizeof(partial_)) {
      partial_n_ = 0;
      last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::BadFrame);
      have_frame_ = false;
      continue;
    }
    std::memcpy(partial_ + partial_n_, buf, static_cast<size_t>(n));
    partial_n_ += static_cast<size_t>(n);
    if (partial_n_ < sizeof(PackedMcuStatus)) {
      break;
    }
    PackedMcuStatus parsed{};
    if (!unpack_mcu_status(partial_, sizeof(PackedMcuStatus), &parsed)) {
      last_bad_reason_ = static_cast<uint8_t>(McuInhibitReason::BadFrame);
      have_frame_ = false;
      partial_n_ = 0;
      continue;
    }
    last_ = parsed;
    have_frame_ = true;
    got = true;
    partial_n_ = 0;
  }
  return got;
}

McuInhibitOutput McuInhibitSocketClient::poll(double now_s, double watchdog_s) {
  if (fd_ < 0) {
    McuInhibitOutput o;
    o.enable = false;
    o.stale = true;
    o.reason_bits = static_cast<uint8_t>(McuInhibitReason::Disconnected);
    o.inhibit_people = true;
    o.inhibit_ground = true;
    o.abort = true;
    return o;
  }
  if (recv_latest()) {
    last_t_s_ = now_s;
  }
  McuInhibitOutput o;
  o.enable = false;
  o.stale = true;
  o.inhibit_people = true;
  o.inhibit_ground = true;
  o.abort = true;
  if (!have_frame_) {
    o.reason_bits = last_bad_reason_;
    if (o.reason_bits == 0) {
      o.reason_bits = static_cast<uint8_t>(McuInhibitReason::PowerOn);
    }
    return o;
  }
  const double age = now_s - last_t_s_;
  o.inhibit_people = last_.inhibit_people != 0;
  o.inhibit_ground = last_.inhibit_ground != 0;
  o.abort = last_.abort != 0;
  o.reason_bits = last_.reason_bits;
  o.stale = last_t_s_ < 0.0 || age >= watchdog_s || age < 0.0;
  if (o.stale) {
    o.enable = false;
    o.reason_bits |= static_cast<uint8_t>(McuInhibitReason::Stale);
    return o;
  }
  o.enable = last_.enable != 0 && !o.inhibit_people && !o.inhibit_ground && !o.abort;
  if (!o.enable && last_.enable == 0 && o.reason_bits == 0) {
    o.reason_bits = static_cast<uint8_t>(McuInhibitReason::Stale);
  }
  return o;
}

std::string unique_mcu_socket_path() {
  const auto ns = std::chrono::steady_clock::now().time_since_epoch().count();
  return "/tmp/cuas_mcu_inhibit_" + std::to_string(::getpid()) + "_" + std::to_string(ns) +
         ".sock";
}

}  // namespace cuas
