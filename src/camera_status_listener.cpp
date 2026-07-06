// Copyright (c) AEtherCam project contributors.
//
// Implements camera_status_listener.hpp. Socket setup mirrors DhcpLiteResponder::run() (see that
// file) minus SO_BROADCAST, which this unicast-only listener has no need for.

#include "aether_cam_driver/camera_status_listener.hpp"

#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <utility>
#include <vector>

namespace aether_cam_driver
{

CameraStatusListener::CameraStatusListener(std::string interface, uint16_t listen_port)
: interface_(std::move(interface)), listen_port_(listen_port)
{
}

CameraStatusListener::~CameraStatusListener()
{
  // Signal any in-progress run() loop to wind down. If run() is executing on another thread, the
  // caller (aether_cam_node::shutdown()) is expected to join that thread before this object is
  // destroyed; this is a defensive best-effort close in case run() was never invoked or exited
  // without cleaning up.
  stop();
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool CameraStatusListener::run(CameraStatusCallback on_status)
{
  socket_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_fd_ < 0) {
    return false;
  }

  const int enable = 1;
  if (::setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable)) < 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }
  // SO_BINDTODEVICE requires CAP_NET_RAW (not CAP_NET_ADMIN) -- matches the plan's Privilege Plan
  // and DhcpLiteResponder's identical use of it; no new capability requirement introduced here.
  if (::setsockopt(
        socket_fd_, SOL_SOCKET, SO_BINDTODEVICE, interface_.c_str(),
        static_cast<socklen_t>(interface_.size())) < 0)
  {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }

  // Bounds the blocking time of each recvfrom() call so the loop below can periodically notice
  // running_ having been cleared by stop() -- without it, a single recvfrom() with nothing
  // pending could block forever, the same "SO_RCVTIMEO for clean shutdown" mechanism
  // DhcpLiteResponder::run() uses.
  struct timeval recv_timeout{};
  recv_timeout.tv_sec = 0;
  recv_timeout.tv_usec = 200000;  // 200ms poll granularity for stop().
  if (::setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &recv_timeout, sizeof(recv_timeout)) < 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }

  struct sockaddr_in bind_addr{};
  bind_addr.sin_family = AF_INET;
  bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  bind_addr.sin_port = htons(listen_port_);
  if (::bind(socket_fd_, reinterpret_cast<struct sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }

  running_ = true;

  std::vector<uint8_t> recv_buffer(1024);
  while (running_.load()) {
    struct sockaddr_in from_addr{};
    socklen_t from_len = sizeof(from_addr);
    const ssize_t received = ::recvfrom(
      socket_fd_, recv_buffer.data(), recv_buffer.size(), 0,
      reinterpret_cast<struct sockaddr *>(&from_addr), &from_len);

    if (received < 0) {
      // EAGAIN/EWOULDBLOCK is the expected SO_RCVTIMEO poll timeout; EINTR is a benign signal
      // interruption. Both just mean "go re-check running_ and try again". Anything else is an
      // unexpected socket-level failure -- stop cleanly rather than spin on a broken fd.
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        continue;
      }
      break;
    }

    // The payload itself is deliberately not inspected -- see the class doc comment: arrival
    // alone is the signal, regardless of content.
    char ip_text[INET_ADDRSTRLEN] = {0};
    if (::inet_ntop(AF_INET, &from_addr.sin_addr, ip_text, sizeof(ip_text)) != nullptr && on_status) {
      on_status(std::string(ip_text));
    }
  }

  ::close(socket_fd_);
  socket_fd_ = -1;
  running_ = false;
  return true;
}

void CameraStatusListener::stop()
{
  running_ = false;
}

}  // namespace aether_cam_driver
