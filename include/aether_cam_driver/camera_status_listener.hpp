// Copyright (c) AEtherCam project contributors.
//
// A persistent UDP listener on the stream-start probe port that detects a camera announcing
// itself, so the stream-start message can be (re-)sent in reaction rather than raced against
// DHCP assignment timing, and that ACKs each status ping the way the OEM host does. See
// aether_cam_node's class doc comment for the full handshake design.

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

namespace aether_cam_driver
{

// ---- management-protocol envelope (UDP probe_port, default 30456) ----

/// Every management message starts with a 24-byte envelope of six big-endian uint32 words,
/// followed by an optional body: w0 total length (envelope + body), w1 result, w2 (echoed; 0 in
/// every sample seen), w3 message kind, w4 destination octet (last IP octet of the request's
/// recipient; a reply echoes the request's value), w5 opcode (echoed in a reply).
constexpr size_t MGMT_ENVELOPE_LEN = 24;

/// w1 values.
constexpr uint32_t MGMT_RESULT_REQUEST = 0;
constexpr uint32_t MGMT_RESULT_SUCCESS = 1;
constexpr uint32_t MGMT_RESULT_ERROR = 2;

/// w3 values.
constexpr uint32_t MGMT_KIND_COMMAND = 0x4c;
constexpr uint32_t MGMT_KIND_STATUS_PING = 0x4e;

/// The six envelope words, in wire order, already converted to host byte order.
struct MgmtEnvelope
{
  uint32_t length = 0;
  uint32_t result = 0;
  uint32_t reserved = 0;
  uint32_t kind = 0;
  uint32_t dest_octet = 0;
  uint32_t opcode = 0;
};

/// Parses the envelope at the start of a received datagram. Returns std::nullopt if `len` is
/// shorter than MGMT_ENVELOPE_LEN or if w0 (total length) is not equal to `len`.
std::optional<MgmtEnvelope> parse_mgmt_envelope(const uint8_t * data, size_t len);

/// Writes `envelope` as six big-endian uint32 words.
std::array<uint8_t, MGMT_ENVELOPE_LEN> serialize_mgmt_envelope(const MgmtEnvelope & envelope);

/// If `data`/`len` is a valid status ping (parse_mgmt_envelope() succeeds, w1 ==
/// MGMT_RESULT_REQUEST, w3 == MGMT_KIND_STATUS_PING), returns the ACK the OEM host sends back: an
/// envelope with no body, w0 = MGMT_ENVELOPE_LEN, w1 = MGMT_RESULT_SUCCESS, and w2..w5 copied
/// from the ping. Returns std::nullopt for anything else (no reply must be sent).
std::optional<std::array<uint8_t, MGMT_ENVELOPE_LEN>> build_status_ping_ack(
  const uint8_t * data, size_t len);

/// Fired once per received UDP datagram on the listen port, with the sender's IP address --
/// deliberately not the payload: the camera sends a status ping every 2s regardless of
/// streaming state, so for the node this is only a liveness/reachability signal. The body of
/// the ping is not decoded; its arrival alone reliably means the camera is up and
/// ARP-reachable. (The envelope is parsed, but only to ACK the ping -- see run().)
using CameraStatusCallback = std::function<void(const std::string & camera_ip)>;

/// One persistent UDP socket (SO_REUSEADDR + SO_BINDTODEVICE(interface), bound to
/// (0.0.0.0, listen_port)) that reports every datagram it receives via a callback, for as long
/// as run() is executing. Unlike StreamStartProber (which sends-then-waits for one specific
/// reply on a short-lived socket), this socket stays open for the node's entire live-mode
/// lifetime, so it can never miss a status packet the way a narrow post-DHCP probe window can.
///
/// The camera waits up to 1000ms for an ACK to each status ping and raises error 14
/// (PROTO_TIMEOUT) when none arrives, so by default (`ack_status_pings`) run() answers every
/// valid ping with build_status_ping_ack(), from this same socket, back to the ping's source IP
/// and port.
class CameraStatusListener
{
public:
  /// `interface` is the SO_BINDTODEVICE target (matches DhcpLiteConfig::interface / the
  /// `interface` ROS2 parameter). `listen_port` matches the `probe_port` ROS2 parameter -- the
  /// camera sends its status packets to/from this same port. `ack_status_pings` matches the
  /// `ack_status_pings` ROS2 parameter.
  CameraStatusListener(std::string interface, uint16_t listen_port, bool ack_status_pings = true);
  ~CameraStatusListener();

  CameraStatusListener(const CameraStatusListener &) = delete;
  CameraStatusListener & operator=(const CameraStatusListener &) = delete;

  /// Opens the socket, then blocks: for every datagram received, first sends the ACK if it is a
  /// valid status ping (and ack_status_pings is set), then invokes `on_status(sender_ip)`, until
  /// stop() is called from another thread. Intended to run on its own std::thread (see
  /// aether_cam_node). Returns false if the socket could not be opened/configured/bound (the
  /// thread should then exit without calling stop()).
  bool run(CameraStatusCallback on_status);

  /// Signals run()'s loop to exit and unblocks any pending recvfrom(). Safe to call from any
  /// thread.
  void stop();

private:
  std::string interface_;
  uint16_t listen_port_;
  bool ack_status_pings_;

  int socket_fd_ = -1;
  std::atomic<bool> running_{false};
};

}  // namespace aether_cam_driver
