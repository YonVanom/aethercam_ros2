// Copyright (c) AEtherCam project contributors.
//
// One UDP socket implementing the camera's BOOTP-flavored DHCP-lite DISCOVER/OFFER exchange
// (verified against standard BOOTP layout).

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{

/// interface/ports/IP-pool configuration for one DhcpLiteResponder instance. Field names match
/// the corresponding aether_cam_node ROS2 parameters.
struct DhcpLiteConfig
{
  /// SO_BINDTODEVICE target, e.g. "enp5s0.73" (the `interface` ROS2 parameter).
  std::string interface;
  /// `dhcp_listen_port` ROS2 parameter: local port DISCOVER packets are received on. Plan
  /// default 10067.
  uint16_t listen_port = 10067;
  /// `dhcp_client_port` ROS2 parameter: destination port OFFER packets are broadcast to. Plan
  /// default 10068.
  uint16_t client_port = 10068;
  /// `ip_base` ROS2 parameter: base of the offered address pool. Plan default "160.48.199.0".
  std::string ip_base = "160.48.199.0";
  /// `ip_range_start` ROS2 parameter: first offered last-octet offset from ip_base, inclusive.
  /// Plan default 10.
  int ip_range_start = 10;
  /// `ip_range_end` ROS2 parameter: last offered last-octet offset from ip_base, inclusive.
  /// Plan default 126.
  int ip_range_end = 126;
};

/// Fired once per processed DISCOVER -- both the first time a MAC is assigned an IP, and every
/// repeat DISCOVER a MAC sends afterward for the IP it already has (`is_new_assignment`
/// distinguishes the two; assignments are never re-issued or changed on a repeat -- they are
/// in-memory only and never persisted across restarts). The repeat case matters: a
/// camera whose network stack reinitializes (e.g. after a brief link drop) commonly re-sends
/// DISCOVER, which is a faster and more direct reconnect signal than waiting on the camera's own
/// status pings to go quiet. Typically wired by the owning aether_cam_node to (indirectly, via
/// its own liveness check) trigger StreamStartProber::probe() again for a camera that reconnects.
using DhcpAssignmentCallback =
  std::function<void(const MacAddress & mac, const std::string & ip, bool is_new_assignment)>;

/// One UDP socket (SO_REUSEADDR + SO_BROADCAST + SO_BINDTODEVICE(interface)) implementing the
/// DISCOVER -> OFFER exchange. In-memory first-come MAC->IP map only; never persisted across
/// restarts. Not copyable (owns a socket fd and a background receive loop via run()/stop()).
class DhcpLiteResponder
{
public:
  // ---- BOOTP/DHCP-lite wire layout ----

  /// Fixed total length of the OFFER packet built by build_offer_packet() -- NOT a constraint on
  /// incoming DISCOVER packets, which are a different (typically much shorter) size in practice;
  /// see MIN_DISCOVER_PACKET_LEN for that.
  static constexpr size_t PACKET_LEN = 300;
  /// Transaction ID: 4 bytes, echoed verbatim from DISCOVER into OFFER.
  static constexpr size_t XID_OFFSET = 4;
  static constexpr size_t XID_LEN = 4;
  /// "yiaddr" (your/offered IP address): 4 bytes, OFFER-only.
  static constexpr size_t YIADDR_OFFSET = 16;
  /// "chaddr" (client hardware address): 6 bytes, the requesting camera's MAC.
  static constexpr size_t CHADDR_OFFSET = 28;
  static constexpr size_t CHADDR_LEN = 6;
  /// Start of the BOOTP vendor-extensions/options area; the 4-byte DHCP magic cookie appears
  /// here.
  static constexpr size_t OPTIONS_OFFSET = 236;
  static constexpr std::array<uint8_t, 4> MAGIC_COOKIE = {0x63, 0x82, 0x53, 0x63};
  /// DHCP message-type option: tag byte 0x35, length byte 0x01, then the type value.
  static constexpr size_t MSG_TYPE_TAG_OFFSET = 240;
  static constexpr size_t MSG_TYPE_VALUE_OFFSET = 242;
  static constexpr uint8_t MSG_TYPE_DISCOVER = 0x01;
  static constexpr uint8_t MSG_TYPE_OFFER = 0x02;
  /// Minimum incoming-packet length for is_discover_packet()/extract_discover_info() to safely
  /// read up through MSG_TYPE_VALUE_OFFSET (comfortably covers CHADDR_OFFSET+CHADDR_LEN and
  /// XID_OFFSET+XID_LEN too). Deliberately not the same constant as PACKET_LEN: a real DISCOVER
  /// is much shorter than the 300-byte OFFER we send back, so gating incoming-packet recognition
  /// on PACKET_LEN would reject every real DISCOVER.
  static constexpr size_t MIN_DISCOVER_PACKET_LEN = MSG_TYPE_VALUE_OFFSET + 1;
  /// Subnet-mask option value used by build_offer_packet(): 255.255.255.128 (/25).
  static constexpr std::array<uint8_t, 4> SUBNET_MASK = {0xff, 0xff, 0xff, 0x80};

  DhcpLiteResponder(DhcpLiteConfig config, DhcpAssignmentCallback on_assignment);
  ~DhcpLiteResponder();

  DhcpLiteResponder(const DhcpLiteResponder &) = delete;
  DhcpLiteResponder & operator=(const DhcpLiteResponder &) = delete;

  /// Opens the socket (SO_REUSEADDR + SO_BROADCAST + SO_BINDTODEVICE(config_.interface), bound
  /// to (0.0.0.0, config_.listen_port)), then blocks: receiving DISCOVER packets, assigning IPs
  /// via assign_ip(), replying with broadcast OFFERs to (255.255.255.255, config_.client_port),
  /// and invoking on_assignment_ for each newly-seen MAC -- until stop() is called from another
  /// thread. Intended to run on its own std::thread (see aether_cam_node). Returns false if the
  /// socket could not be opened/configured/bound (the thread should then exit without calling
  /// stop()).
  bool run();

  /// Signals run()'s loop to exit and unblocks any pending recvfrom(). Safe to call from any
  /// thread.
  void stop();

  /// First-come MAC->IP assignment: returns the already-assigned IP if `mac` has one (without
  /// invoking on_assignment_ again), otherwise allocates the next free address in
  /// [ip_range_start, ip_range_end] of ip_base, records it, invokes on_assignment_(mac, ip),
  /// and returns it. Returns std::nullopt if the pool is exhausted. Thread-safe.
  std::optional<std::string> assign_ip(const MacAddress & mac);

  /// Reverse lookup of assign_ip()'s pool: the MAC that was assigned `ip`, if any. For
  /// CameraStatusListener's callback, which only has a source IP address to work with (a status
  /// packet's sender), not a MAC -- see aether_cam_node::handle_camera_status(). Thread-safe.
  std::optional<MacAddress> find_mac_for_ip(const std::string & ip) const;

  /// Marks `ip` as used in the pool without an associated MAC, so assign_ip() never hands it to
  /// a different camera. Last-resort fallback for a rediscovered camera (see
  /// aether_cam_node::handle_camera_status()) whose MAC couldn't be resolved even via the system
  /// ARP table. A no-op if `ip` is already tracked (by this or assign_ip()). Thread-safe.
  void note_external_ip_in_use(const std::string & ip);

  /// Backfills mac_to_ip_/ip_to_mac_/used_ips_ for a (mac, ip) pair learned some way other than
  /// this responder's own DISCOVER/OFFER exchange -- e.g. resolved via the system ARP table for
  /// a camera that was assigned this IP in a previous run of this node (assignments are
  /// in-memory only -- see the class doc comment) and hasn't re-DISCOVERed since this restart.
  /// Unlike assign_ip(), never invokes on_assignment_: this recovers already-existing state, it
  /// is not a fresh assignment event. A no-op if `mac` already has a recorded assignment.
  /// Thread-safe.
  void record_external_assignment(const MacAddress & mac, const std::string & ip);

private:
  /// Builds a PACKET_LEN-byte BOOTP OFFER packet; layout ported 1:1 from build_offer_packet().
  static std::vector<uint8_t> build_offer_packet(
    const MacAddress & mac, const std::array<uint8_t, XID_LEN> & xid, const std::string & offer_ip);

  /// Parses xid and client MAC out of a DISCOVER packet, per extract_discover_info(). Returns
  /// false if `len < MIN_DISCOVER_PACKET_LEN`.
  static bool extract_discover_info(
    const uint8_t * data, size_t len, std::array<uint8_t, XID_LEN> & xid, MacAddress & mac);

  /// True iff `data` is at least MIN_DISCOVER_PACKET_LEN bytes and carries MAGIC_COOKIE followed
  /// by message type MSG_TYPE_DISCOVER at MSG_TYPE_VALUE_OFFSET (mirrors dhcp_listener()'s inline
  /// check).
  static bool is_discover_packet(const uint8_t * data, size_t len);

  DhcpLiteConfig config_;
  DhcpAssignmentCallback on_assignment_;

  int socket_fd_ = -1;
  std::atomic<bool> running_{false};

  mutable std::mutex assignments_mutex_;
  std::unordered_map<MacKey, std::string, MacAddressHash> mac_to_ip_;
  std::unordered_set<std::string> used_ips_;
  /// Reverse index of mac_to_ip_, kept in sync in assign_ip(); backs find_mac_for_ip().
  std::unordered_map<std::string, MacAddress> ip_to_mac_;
};

}  // namespace aether_cam_driver
