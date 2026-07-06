// Copyright (c) AEtherCam project contributors.
//
// See mac_utils.hpp for the contract these functions implement.

#include "aether_cam_driver/mac_utils.hpp"

#include <net/if.h>
#include <net/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace aether_cam_driver
{

namespace
{

/// Converts one ASCII hex digit ('0'-'9', 'a'-'f', 'A'-'F') to its 0-15 value, or -1 if `c` is
/// not a hex digit.
int hex_digit_value(char c)
{
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f') {
    return c - 'a' + 10;
  }
  if (c >= 'A' && c <= 'F') {
    return c - 'A' + 10;
  }
  return -1;
}

}  // namespace

size_t MacAddressHash::operator()(const MacAddress & mac) const noexcept
{
  // 64-bit FNV-1a over the 6 raw bytes. std::array has no built-in std::hash, and the MAC bytes
  // are already uniformly distributed enough that a simple, dependency-free hash suffices for a
  // std::unordered_map key (see camera_registry.hpp / dhcp_lite_responder.hpp).
  size_t hash = 14695981039346656037ULL;  // FNV offset basis
  for (const uint8_t byte : mac) {
    hash ^= static_cast<size_t>(byte);
    hash *= 1099511628211ULL;  // FNV prime
  }
  return hash;
}

std::string mac_to_colon_string(const MacAddress & mac)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (size_t i = 0; i < mac.size(); ++i) {
    if (i != 0) {
      oss << ':';
    }
    oss << std::setw(2) << static_cast<unsigned int>(mac[i]);
  }
  return oss.str();
}

std::string mac_to_hex_string(const MacAddress & mac)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (const uint8_t byte : mac) {
    oss << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return oss.str();
}

std::string mac_to_fallback_camera_id(const MacAddress & mac)
{
  return "mac_" + mac_to_hex_string(mac);
}

std::optional<MacAddress> parse_mac_string(const std::string & text)
{
  MacAddress mac{};
  size_t byte_idx = 0;
  size_t i = 0;
  const size_t len = text.size();

  while (byte_idx < MAC_ADDRESS_LEN) {
    if (i + 2 > len) {
      return std::nullopt;
    }

    const int hi = hex_digit_value(text[i]);
    const int lo = hex_digit_value(text[i + 1]);
    if (hi < 0 || lo < 0) {
      return std::nullopt;
    }

    mac[byte_idx] = static_cast<uint8_t>((hi << 4) | lo);
    ++byte_idx;
    i += 2;

    if (byte_idx < MAC_ADDRESS_LEN) {
      if (i >= len || (text[i] != ':' && text[i] != '-')) {
        return std::nullopt;
      }
      ++i;
    }
  }

  // Reject trailing garbage after the 6th octet.
  if (i != len) {
    return std::nullopt;
  }

  return mac;
}

std::optional<MacAddress> get_interface_mac(const std::string & interface_name)
{
  if (interface_name.empty() || interface_name.size() >= IFNAMSIZ) {
    return std::nullopt;
  }

  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    return std::nullopt;
  }

  struct ifreq ifr{};
  std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
  ifr.ifr_name[IFNAMSIZ - 1] = '\0';

  const int rc = ::ioctl(fd, SIOCGIFHWADDR, &ifr);
  const int saved_errno = errno;
  ::close(fd);

  if (rc < 0) {
    // Per the header contract: interface does not exist, is not Ethernet, or the ioctl call
    // failed for some other reason -- caller can inspect errno for the reason. Restore errno in
    // case ::close() above touched it.
    errno = saved_errno;
    return std::nullopt;
  }

  if (ifr.ifr_hwaddr.sa_family != ARPHRD_ETHER) {
    return std::nullopt;
  }

  MacAddress mac{};
  std::memcpy(mac.data(), ifr.ifr_hwaddr.sa_data, MAC_ADDRESS_LEN);
  return mac;
}

std::optional<MacAddress> find_mac_via_arp_table(
  const std::string & ip, const std::string & interface_name)
{
  std::ifstream arp_file("/proc/net/arp");
  if (!arp_file.is_open()) {
    return std::nullopt;
  }

  std::string line;
  std::getline(arp_file, line);  // header row, discarded

  // Columns: "IP address  HW type  Flags  HW address  Mask  Device".
  while (std::getline(arp_file, line)) {
    std::istringstream iss(line);
    std::string ip_address, hw_type, flags, hw_address, mask, device;
    if (!(iss >> ip_address >> hw_type >> flags >> hw_address >> mask >> device)) {
      continue;  // malformed row -- skip rather than fail the whole lookup
    }
    if (ip_address != ip || device != interface_name) {
      continue;
    }

    const std::optional<MacAddress> mac = parse_mac_string(hw_address);
    if (!mac.has_value()) {
      continue;
    }
    // An incomplete/unresolved ARP entry reads as all-zeros regardless of the Flags column's
    // exact value -- checking for that directly is simpler than decoding Flags (0x2 == ATF_COM).
    const bool unresolved = std::all_of(mac->begin(), mac->end(), [](uint8_t b) { return b == 0; });
    if (unresolved) {
      continue;
    }
    return mac;
  }

  return std::nullopt;
}

}  // namespace aether_cam_driver
