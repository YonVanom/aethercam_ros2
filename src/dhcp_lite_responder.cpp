// Copyright (c) AEtherCam project contributors.
//
// Implements the BOOTP-flavored DHCP-lite DISCOVER/OFFER exchange declared in
// dhcp_lite_responder.hpp. See dhcp_lite_responder.hpp for the reference byte layout.

#include "aether_cam_driver/dhcp_lite_responder.hpp"

#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

#include "rclcpp/rclcpp.hpp"

namespace aether_cam_driver
{

namespace
{
rclcpp::Logger logger()
{
  return rclcpp::get_logger("aether_cam_driver.dhcp_lite_responder");
}
}  // namespace

DhcpLiteResponder::DhcpLiteResponder(DhcpLiteConfig config, DhcpAssignmentCallback on_assignment)
: config_(std::move(config)), on_assignment_(std::move(on_assignment))
{
}

DhcpLiteResponder::~DhcpLiteResponder()
{
  // Signal any in-progress run() loop to wind down. If run() is executing on another thread,
  // the caller (aether_cam_node::shutdown()) is expected to join that thread before this object
  // is destroyed; this is a defensive best-effort close in case run() was never invoked or
  // exited without cleaning up.
  stop();
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool DhcpLiteResponder::run()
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
  if (::setsockopt(socket_fd_, SOL_SOCKET, SO_BROADCAST, &enable, sizeof(enable)) < 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }
  // SO_BINDTODEVICE requires CAP_NET_RAW (not CAP_NET_ADMIN) -- matches the plan's Privilege Plan.
  if (::setsockopt(
        socket_fd_, SOL_SOCKET, SO_BINDTODEVICE, config_.interface.c_str(),
        static_cast<socklen_t>(config_.interface.size())) < 0)
  {
    ::close(socket_fd_);
    socket_fd_ = -1;
    return false;
  }

  // Bounds the blocking time of each recvfrom() call so the loop below can periodically notice
  // running_ having been cleared by stop() -- this is the "SO_RCVTIMEO for clean shutdown"
  // mechanism; without it a single recvfrom() with no pending DISCOVER could block forever.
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
  bind_addr.sin_port = htons(config_.listen_port);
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

    const size_t len = static_cast<size_t>(received);
    if (!is_discover_packet(recv_buffer.data(), len)) {
      continue;
    }

    std::array<uint8_t, XID_LEN> xid{};
    MacAddress mac{};
    if (!extract_discover_info(recv_buffer.data(), len, xid, mac)) {
      continue;
    }

    // assign_ip() invokes on_assignment_ itself (every processed DISCOVER, new or repeat); see
    // its doc comment.
    const std::optional<std::string> offer_ip = assign_ip(mac);
    if (!offer_ip.has_value()) {
      continue;
    }

    const std::vector<uint8_t> offer_packet = build_offer_packet(mac, xid, *offer_ip);

    struct sockaddr_in dest_addr{};
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(config_.client_port);
    dest_addr.sin_addr.s_addr = htonl(INADDR_BROADCAST);  // 255.255.255.255
    const ssize_t sent = ::sendto(
      socket_fd_, offer_packet.data(), offer_packet.size(), 0,
      reinterpret_cast<struct sockaddr *>(&dest_addr), sizeof(dest_addr));

    if (sent >= 0 && static_cast<size_t>(sent) == offer_packet.size()) {
      RCLCPP_INFO(
        logger(), "Sent OFFER: %s -> %s (broadcast, port %u)",
        mac_to_colon_string(mac).c_str(), offer_ip->c_str(),
        static_cast<unsigned>(config_.client_port));
    } else {
      RCLCPP_WARN(
        logger(), "Failed to send OFFER: %s -> %s (%s)",
        mac_to_colon_string(mac).c_str(), offer_ip->c_str(), std::strerror(errno));
    }
  }

  ::close(socket_fd_);
  socket_fd_ = -1;
  running_ = false;
  return true;
}

void DhcpLiteResponder::stop()
{
  running_ = false;
}

std::optional<std::string> DhcpLiteResponder::assign_ip(const MacAddress & mac)
{
  std::string assigned_ip;
  bool newly_assigned = false;
  bool already_assigned = false;

  {
    std::lock_guard<std::mutex> lock(assignments_mutex_);

    const auto existing = mac_to_ip_.find(mac);
    if (existing != mac_to_ip_.end()) {
      assigned_ip = existing->second;
      already_assigned = true;
    } else {
      struct in_addr base_addr{};
      if (::inet_pton(AF_INET, config_.ip_base.c_str(), &base_addr) != 1) {
        return std::nullopt;
      }
      const uint32_t base_host_order = ntohl(base_addr.s_addr);

      for (int offset = config_.ip_range_start; offset <= config_.ip_range_end; ++offset) {
        // `BASE_IP + offset` adds to the full 32-bit address value, not just the last octet --
        // for the documented default "x.y.z.0" base/0-126 range, the addition never carries into
        // a higher octet, so this is equivalent to simply incrementing the last octet.
        const uint32_t candidate_host_order = base_host_order + static_cast<uint32_t>(offset);
        struct in_addr candidate_addr{};
        candidate_addr.s_addr = htonl(candidate_host_order);

        char ip_text[INET_ADDRSTRLEN] = {0};
        if (::inet_ntop(AF_INET, &candidate_addr, ip_text, sizeof(ip_text)) == nullptr) {
          continue;
        }

        const std::string candidate_ip(ip_text);
        if (used_ips_.find(candidate_ip) == used_ips_.end()) {
          mac_to_ip_.emplace(mac, candidate_ip);
          used_ips_.insert(candidate_ip);
          ip_to_mac_.emplace(candidate_ip, mac);
          assigned_ip = candidate_ip;
          newly_assigned = true;
          break;
        }
      }
    }
  }

  if (!already_assigned && !newly_assigned) {
    return std::nullopt;  // Pool exhausted.
  }

  // Fired outside assignments_mutex_ deliberately: on_assignment_ (wired to
  // aether_cam_node::handle_dhcp_assignment()) is a small, fast callback, but there's no reason
  // to hold this lock across an into-user-code call regardless. Fired for both a brand-new
  // assignment and a repeat DISCOVER for an already-assigned MAC -- see DhcpAssignmentCallback's
  // doc comment for why the repeat case matters (it's a reconnect signal).
  if (on_assignment_) {
    on_assignment_(mac, assigned_ip, newly_assigned);
  }
  return assigned_ip;
}

std::optional<MacAddress> DhcpLiteResponder::find_mac_for_ip(const std::string & ip) const
{
  std::lock_guard<std::mutex> lock(assignments_mutex_);
  const auto it = ip_to_mac_.find(ip);
  if (it == ip_to_mac_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void DhcpLiteResponder::note_external_ip_in_use(const std::string & ip)
{
  std::lock_guard<std::mutex> lock(assignments_mutex_);
  used_ips_.insert(ip);
}

void DhcpLiteResponder::record_external_assignment(const MacAddress & mac, const std::string & ip)
{
  std::lock_guard<std::mutex> lock(assignments_mutex_);
  if (mac_to_ip_.find(mac) != mac_to_ip_.end()) {
    return;  // Already known -- don't overwrite.
  }
  mac_to_ip_.emplace(mac, ip);
  used_ips_.insert(ip);
  ip_to_mac_.emplace(ip, mac);
}

std::vector<uint8_t> DhcpLiteResponder::build_offer_packet(
  const MacAddress & mac, const std::array<uint8_t, XID_LEN> & xid, const std::string & offer_ip)
{
  std::vector<uint8_t> offer(PACKET_LEN, 0x00);

  offer[0] = 0x02;  // op: BOOTREPLY
  offer[1] = 0x01;  // htype: Ethernet
  offer[2] = 0x06;  // hlen: 6
  offer[3] = 0x00;  // hops

  std::copy(xid.begin(), xid.end(), offer.begin() + static_cast<std::ptrdiff_t>(XID_OFFSET));
  // offer[8:16] (secs, flags, ciaddr) intentionally left zero -- not needed by this camera.

  struct in_addr yiaddr{};
  if (::inet_pton(AF_INET, offer_ip.c_str(), &yiaddr) == 1) {
    std::memcpy(offer.data() + YIADDR_OFFSET, &yiaddr.s_addr, 4);
  }
  // offer[20:28] (siaddr, giaddr) intentionally left zero -- not needed by this camera.

  std::copy(mac.begin(), mac.end(), offer.begin() + static_cast<std::ptrdiff_t>(CHADDR_OFFSET));
  // offer[34:236] (chaddr padding, sname, file) intentionally left zero -- not needed by this
  // camera.

  std::copy(
    MAGIC_COOKIE.begin(), MAGIC_COOKIE.end(),
    offer.begin() + static_cast<std::ptrdiff_t>(OPTIONS_OFFSET));

  offer[MSG_TYPE_TAG_OFFSET] = 0x35;      // DHCP option 53 (message type)
  offer[MSG_TYPE_TAG_OFFSET + 1] = 0x01;  // option length: 1
  offer[MSG_TYPE_VALUE_OFFSET] = MSG_TYPE_OFFER;

  offer[243] = 0x01;  // DHCP option 1 (subnet mask)
  offer[244] = 0x04;  // option length: 4
  std::copy(SUBNET_MASK.begin(), SUBNET_MASK.end(), offer.begin() + 245);
  offer[249] = 0xff;  // end-of-options marker

  return offer;
}

bool DhcpLiteResponder::extract_discover_info(
  const uint8_t * data, size_t len, std::array<uint8_t, XID_LEN> & xid, MacAddress & mac)
{
  if (data == nullptr || len < MIN_DISCOVER_PACKET_LEN) {
    return false;
  }
  std::copy(data + XID_OFFSET, data + XID_OFFSET + XID_LEN, xid.begin());
  std::copy(data + CHADDR_OFFSET, data + CHADDR_OFFSET + CHADDR_LEN, mac.begin());
  return true;
}

bool DhcpLiteResponder::is_discover_packet(const uint8_t * data, size_t len)
{
  if (data == nullptr || len < MIN_DISCOVER_PACKET_LEN) {
    return false;
  }
  if (!std::equal(MAGIC_COOKIE.begin(), MAGIC_COOKIE.end(), data + OPTIONS_OFFSET)) {
    return false;
  }
  return data[MSG_TYPE_TAG_OFFSET] == 0x35 && data[MSG_TYPE_TAG_OFFSET + 1] == 0x01 &&
         data[MSG_TYPE_VALUE_OFFSET] == MSG_TYPE_DISCOVER;
}

}  // namespace aether_cam_driver
