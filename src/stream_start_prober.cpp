// Copyright (c) AEtherCam project contributors.
//
// Implements the stream-start probe declared in stream_start_prober.hpp. See that header for the
// reference byte layout.

#include "aether_cam_driver/stream_start_prober.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <chrono>

namespace aether_cam_driver
{

StreamStartProber::StreamStartProber(std::string interface, uint16_t probe_port)
: interface_(std::move(interface)), probe_port_(probe_port)
{
}

bool StreamStartProber::probe(const std::string & camera_ip, std::chrono::milliseconds timeout)
{
  const std::optional<MacAddress> host_mac = get_interface_mac(interface_);
  if (!host_mac.has_value()) {
    return false;
  }

  struct sockaddr_in camera_addr{};
  camera_addr.sin_family = AF_INET;
  camera_addr.sin_port = htons(probe_port_);
  if (::inet_pton(AF_INET, camera_ip.c_str(), &camera_addr.sin_addr) != 1) {
    return false;
  }
  // s_addr is stored in network byte order regardless of host endianness, so byte index 3 is
  // always the last dotted-decimal octet -- this camera's own identity byte (see
  // PROBE_CAMERA_ID_OFFSET's doc comment).
  const uint8_t camera_id =
    reinterpret_cast<const uint8_t *>(&camera_addr.sin_addr.s_addr)[3];

  const std::vector<uint8_t> message = build_probe_message(*host_mac, camera_id);

  const int sock_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_fd < 0) {
    return false;
  }

  bool success = false;

  const int enable = 1;
  if (::setsockopt(sock_fd, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable)) == 0) {
    // Binds and sends from the same PROBE_PORT on the local (ephemeral-address) side.
    struct sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    local_addr.sin_port = htons(probe_port_);

    struct timeval recv_timeout{};
    recv_timeout.tv_sec = static_cast<time_t>(timeout.count() / 1000);
    recv_timeout.tv_usec = static_cast<suseconds_t>((timeout.count() % 1000) * 1000);

    if (::bind(sock_fd, reinterpret_cast<struct sockaddr *>(&local_addr), sizeof(local_addr)) == 0 &&
        ::setsockopt(sock_fd, SOL_SOCKET, SO_RCVTIMEO, &recv_timeout, sizeof(recv_timeout)) == 0)
    {
      // A single send, not a resend loop -- see DEFAULT_TIMEOUT's doc comment: probe() is only
      // called in response to the camera itself having just pinged this host, so its IP is
      // already known-reachable.
      const ssize_t sent = ::sendto(
        sock_fd, message.data(), message.size(), 0,
        reinterpret_cast<struct sockaddr *>(&camera_addr), sizeof(camera_addr));

      if (sent >= 0 && static_cast<size_t>(sent) == message.size()) {
        std::array<uint8_t, 1024> response{};
        const ssize_t received =
          ::recvfrom(sock_fd, response.data(), response.size(), 0, nullptr, nullptr);
        if (received > static_cast<ssize_t>(PROBE_REPLY_RESULT_OFFSET) &&
            response[PROBE_REPLY_RESULT_OFFSET] == PROBE_REPLY_SUCCESS)
        {
          success = true;
        }
      }
    }
  }

  ::close(sock_fd);
  return success;
}

std::vector<uint8_t> StreamStartProber::build_probe_message(
  const MacAddress & host_mac, uint8_t camera_id)
{
  std::vector<uint8_t> message;
  message.reserve(PROBE_MESSAGE_LEN);

  message.insert(message.end(), PROBE_MESSAGE_PREFIX.begin(), PROBE_MESSAGE_PREFIX.end());
  message[PROBE_CAMERA_ID_OFFSET] = camera_id;

  // mac_to_colon_string() always produces "xx:xx:xx:xx:xx:xx" == PROBE_MAC_ASCII_LEN (17) ASCII
  // bytes, the format this camera expects.
  const std::string mac_ascii = mac_to_colon_string(host_mac);
  message.insert(message.end(), mac_ascii.begin(), mac_ascii.end());

  message.insert(message.end(), PROBE_MESSAGE_SUFFIX.begin(), PROBE_MESSAGE_SUFFIX.end());

  return message;
}

}  // namespace aether_cam_driver
