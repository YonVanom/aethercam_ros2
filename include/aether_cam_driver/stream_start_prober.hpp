// Copyright (c) AEtherCam project contributors.
//
// Sends the fixed start-stream probe that tells a DHCP-lite-discovered camera to begin
// streaming AVTP frames to this host.

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{

/// Sends the stream-start probe to one camera IP at a time and interprets its reply. Not
/// tied to any one camera -- probe_port and interface are fixed at construction, camera_ip
/// varies per call.
class StreamStartProber
{
public:
  // ---- wire layout ----

  /// Total probe message length in bytes -- also the value encoded in the big-endian uint32
  /// length field at message offset 0 (0x00000031 == 49).
  static constexpr size_t PROBE_MESSAGE_LEN = 49;

  /// The 30 prefix bytes preceding the spliced-in ASCII MAC string. Byte PROBE_CAMERA_ID_OFFSET
  /// (index 19 here, left 0 in this template) is not fixed -- see that constant's doc comment.
  static constexpr std::array<uint8_t, 30> PROBE_MESSAGE_PREFIX = {
    0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4c,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x12, 0x13, 0x0a, 0x11};

  /// Offset (within PROBE_MESSAGE_PREFIX) that must be set to the destination camera's own
  /// identity byte -- its assigned IP's last octet. Every camera appends this same value as the
  /// trailing byte of its own status pings, and a probe only succeeds when this byte matches the
  /// camera being probed (see docs/PROTOCOL.md).
  static constexpr size_t PROBE_CAMERA_ID_OFFSET = 19;

  /// Offset (from the start of the message) at which the ASCII MAC string is spliced in.
  static constexpr size_t PROBE_MAC_ASCII_OFFSET = 30;
  /// strlen("xx:xx:xx:xx:xx:xx") -- the spliced-in MAC is ASCII, colon-separated, lowercase hex
  /// (see mac_to_colon_string()), the format this camera expects.
  static constexpr size_t PROBE_MAC_ASCII_LEN = 17;

  /// The 2 fixed trailer bytes following the spliced-in ASCII MAC.
  static constexpr std::array<uint8_t, 2> PROBE_MESSAGE_SUFFIX = {0x18, 0x00};

  /// Offset of the result code in a reply. PROBE_REPLY_SUCCESS means the stream is starting;
  /// PROBE_REPLY_REJECTED means the request was ignored (e.g. PROBE_CAMERA_ID_OFFSET didn't
  /// match this camera).
  static constexpr size_t PROBE_REPLY_RESULT_OFFSET = 7;
  static constexpr uint8_t PROBE_REPLY_SUCCESS = 0x01;
  static constexpr uint8_t PROBE_REPLY_REJECTED = 0x02;

  /// Send-then-wait timeout for one probe() call. A single attempt is enough: probe() is only
  /// called in reaction to the camera itself having just pinged this host (see
  /// CameraStatusListener), which both confirms reachability and means ARP for the camera's IP
  /// is already resolved, and a probe is retried again on the camera's own ping cadence if it
  /// still isn't streaming -- so there's no need for an internal retry loop here. Also exposed as
  /// the `probe_timeout_ms` ROS parameter (see aether_cam_node) rather than only living here.
  static constexpr std::chrono::milliseconds DEFAULT_TIMEOUT{3000};

  /// `interface` is used to look up this host's own hardware MAC (via get_interface_mac()) to
  /// splice into every probe message. `probe_port` is both the local bind port and the camera's
  /// listening port (binds and sends from the same port; default 30456).
  StreamStartProber(std::string interface, uint16_t probe_port);

  /// Builds the probe message (build_probe_message()) with `interface_`'s own hardware MAC
  /// spliced in and PROBE_CAMERA_ID_OFFSET set to `camera_ip`'s own last octet (see that
  /// constant's doc comment -- required for the probe to succeed against anything but a camera
  /// assigned x.x.x.10), sends it once via UDP to (camera_ip, probe_port_), and waits up to
  /// `timeout` for a reply (see DEFAULT_TIMEOUT for why a single attempt, not an internal retry
  /// loop, is the right amount of work for one call now). Returns true iff a reply is received
  /// and its PROBE_REPLY_RESULT_OFFSET byte == PROBE_REPLY_SUCCESS; returns false on timeout, a
  /// send/recv error, a PROBE_REPLY_REJECTED (or any other unrecognized) result code, if
  /// `camera_ip` fails to parse, or if this host's MAC could not be read from `interface_`.
  bool probe(const std::string & camera_ip, std::chrono::milliseconds timeout = DEFAULT_TIMEOUT);

private:
  /// Assembles PROBE_MESSAGE_PREFIX (with PROBE_CAMERA_ID_OFFSET patched to `camera_id`) +
  /// mac_to_colon_string(host_mac) (ASCII, PROBE_MAC_ASCII_LEN bytes) + PROBE_MESSAGE_SUFFIX, for
  /// a total of PROBE_MESSAGE_LEN bytes.
  static std::vector<uint8_t> build_probe_message(const MacAddress & host_mac, uint8_t camera_id);

  std::string interface_;
  uint16_t probe_port_;
};

}  // namespace aether_cam_driver
