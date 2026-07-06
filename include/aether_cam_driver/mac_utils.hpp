// Copyright (c) AEtherCam project contributors.
//
// Small, dependency-free helpers for working with 6-byte Ethernet/BOOTP hardware addresses.
// Shared by avtp_frame.hpp (stream_id[0:6] / src-MAC checks), camera_registry.hpp (map key +
// fallback camera_id), dhcp_lite_responder.hpp (chaddr field), and stream_start_prober.hpp
// (splicing the host's own MAC into the probe message).

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace aether_cam_driver
{

/// Raw 6-byte Ethernet/BOOTP hardware address, in network byte order (mac[0] is the first byte
/// on the wire / first octet of a colon-separated string).
using MacAddress = std::array<uint8_t, 6>;

constexpr size_t MAC_ADDRESS_LEN = 6;

/// Alias used as the key type for the MAC-keyed maps in camera_registry.hpp and
/// dhcp_lite_responder.hpp -- identical to MacAddress, named separately to match the plan's
/// "MacKey" terminology.
using MacKey = MacAddress;

/// Hash functor so MacAddress (a std::array) can key a std::unordered_map -- std::array has no
/// std::hash specialization out of the box.
struct MacAddressHash
{
  size_t operator()(const MacAddress & mac) const noexcept;
};

/// Formats `mac` as "xx:xx:xx:xx:xx:xx", lowercase hex, colon-separated -- the format
/// stream_start_prober splices into the start-stream probe message.
std::string mac_to_colon_string(const MacAddress & mac);

/// Formats `mac` as lowercase hex with no separators, e.g. "5cf8006e48" (12 hex chars for 6
/// bytes).
std::string mac_to_hex_string(const MacAddress & mac);

/// Returns "mac_" + mac_to_hex_string(mac), e.g. "mac_5cf8006e48" -- the deterministic fallback
/// camera_id camera_registry uses when a discovered MAC has no static camera_macs/camera_names
/// entry. Chosen because it is the only naming scheme that is deterministic across restarts
/// without configuration.
std::string mac_to_fallback_camera_id(const MacAddress & mac);

/// Parses "xx:xx:xx:xx:xx:xx" (colon- or dash-separated hex octets, case-insensitive) into a
/// MacAddress. Returns std::nullopt if `text` is not a well-formed 6-octet MAC string.
std::optional<MacAddress> parse_mac_string(const std::string & text);

/// Reads the hardware MAC address of local network interface `interface_name` via
/// ioctl(SIOCGIFHWADDR). Returns std::nullopt if the interface does not exist, is not Ethernet,
/// or the ioctl call fails (check errno for the reason).
std::optional<MacAddress> get_interface_mac(const std::string & interface_name);

/// Looks up the MAC address associated with `ip` on `interface_name` via the kernel's neighbor/
/// ARP table (/proc/net/arp) -- already populated by the kernel as a side effect of exchanging
/// any IP traffic with that address, so this needs no raw sockets or extra privileges. Returns
/// std::nullopt if there is no complete (resolved) entry for `ip` on `interface_name` -- e.g. the
/// entry expired from inactivity, is still mid-resolution, or no traffic has been exchanged yet.
std::optional<MacAddress> find_mac_via_arp_table(
  const std::string & ip, const std::string & interface_name);

}  // namespace aether_cam_driver
