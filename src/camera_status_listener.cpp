// Copyright (c) AEtherCam project contributors.
//
// Implements camera_status_listener.hpp. Socket setup mirrors DhcpLiteResponder::run() (see that
// file) minus SO_BROADCAST, which this unicast-only listener has no need for.
//
// Reference status ping / ACK pair (registered_1.pcapng sample capture, OEM host
// 160.48.199.6, camera 160.48.199.10, both on port 30456):
//   ping 00000027 00000000 00000000 0000004e 00000006 00000000 + 15-byte body (39 bytes)
//   ACK  00000018 00000001 00000000 0000004e 00000006 00000000                (24 bytes)

#include "aether_cam_driver/camera_status_listener.hpp"

#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace aether_cam_driver
{

namespace
{
rclcpp::Logger logger()
{
  return rclcpp::get_logger("aether_cam_driver.camera_status_listener");
}

uint32_t read_be32(const uint8_t * p)
{
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

void write_be32(uint8_t * p, uint32_t value)
{
  p[0] = static_cast<uint8_t>(value >> 24);
  p[1] = static_cast<uint8_t>(value >> 16);
  p[2] = static_cast<uint8_t>(value >> 8);
  p[3] = static_cast<uint8_t>(value);
}
}  // namespace

std::optional<MgmtEnvelope> parse_mgmt_envelope(const uint8_t * data, size_t len)
{
  if (data == nullptr || len < MGMT_ENVELOPE_LEN) {
    return std::nullopt;
  }
  MgmtEnvelope envelope;
  envelope.length = read_be32(data);
  envelope.result = read_be32(data + 4);
  envelope.reserved = read_be32(data + 8);
  envelope.kind = read_be32(data + 12);
  envelope.dest_octet = read_be32(data + 16);
  envelope.opcode = read_be32(data + 20);
  if (envelope.length != len) {
    return std::nullopt;
  }
  return envelope;
}

std::array<uint8_t, MGMT_ENVELOPE_LEN> serialize_mgmt_envelope(const MgmtEnvelope & envelope)
{
  std::array<uint8_t, MGMT_ENVELOPE_LEN> bytes{};
  write_be32(bytes.data(), envelope.length);
  write_be32(bytes.data() + 4, envelope.result);
  write_be32(bytes.data() + 8, envelope.reserved);
  write_be32(bytes.data() + 12, envelope.kind);
  write_be32(bytes.data() + 16, envelope.dest_octet);
  write_be32(bytes.data() + 20, envelope.opcode);
  return bytes;
}

std::optional<std::array<uint8_t, MGMT_ENVELOPE_LEN>> build_status_ping_ack(
  const uint8_t * data, size_t len)
{
  const std::optional<MgmtEnvelope> ping = parse_mgmt_envelope(data, len);
  if (!ping.has_value() || ping->result != MGMT_RESULT_REQUEST ||
    ping->kind != MGMT_KIND_STATUS_PING)
  {
    return std::nullopt;
  }
  // Same envelope as the ping (w2..w5: reserved, kind, destination octet, opcode all echoed),
  // with no body and the result set to success.
  MgmtEnvelope ack = *ping;
  ack.length = static_cast<uint32_t>(MGMT_ENVELOPE_LEN);
  ack.result = MGMT_RESULT_SUCCESS;
  return serialize_mgmt_envelope(ack);
}

CameraStatusListener::CameraStatusListener(
  std::string interface, uint16_t listen_port, bool ack_status_pings)
: interface_(std::move(interface)), listen_port_(listen_port), ack_status_pings_(ack_status_pings)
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

  // Only the first failure in a row is logged at WARN; repeats (one per ping, every 2s, for as
  // long as the cause lasts) go to DEBUG so a persistent failure doesn't flood the log.
  bool last_ack_failed = false;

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

    char ip_text[INET_ADDRSTRLEN] = {0};
    const bool have_ip_text =
      ::inet_ntop(AF_INET, &from_addr.sin_addr, ip_text, sizeof(ip_text)) != nullptr;

    // ACK first, before on_status(): the camera only waits 1000ms for it, and on_status() can be
    // slow (e.g. an ARP-table lookup). Sent from this socket (bound to listen_port_) back to the
    // ping's own source address and port.
    if (ack_status_pings_) {
      const auto ack =
        build_status_ping_ack(recv_buffer.data(), static_cast<size_t>(received));
      if (ack.has_value()) {
        const ssize_t sent = ::sendto(
          socket_fd_, ack->data(), ack->size(), 0,
          reinterpret_cast<struct sockaddr *>(&from_addr), from_len);
        if (sent < 0 || static_cast<size_t>(sent) != ack->size()) {
          const char * reason = sent < 0 ? std::strerror(errno) : "short send";
          if (!last_ack_failed) {
            RCLCPP_WARN(
              logger(),
              "Failed to ACK status ping from %s (%s); repeats logged at DEBUG until one succeeds",
              have_ip_text ? ip_text : "?", reason);
          } else {
            RCLCPP_DEBUG(
              logger(), "Failed to ACK status ping from %s (%s)",
              have_ip_text ? ip_text : "?", reason);
          }
          last_ack_failed = true;
        } else {
          last_ack_failed = false;
        }
      }
    }

    // Beyond the ACK above, the payload is not inspected -- see CameraStatusCallback's doc
    // comment: arrival alone is the liveness signal, regardless of content.
    if (have_ip_text && on_status) {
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
