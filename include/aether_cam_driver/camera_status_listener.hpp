// Copyright (c) AEtherCam project contributors.
//
// A persistent UDP listener on the stream-start probe port that detects a camera announcing
// itself, so the stream-start message can be (re-)sent in reaction rather than raced against
// DHCP assignment timing. See aether_cam_node's class doc comment for the full handshake design.

#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>

namespace aether_cam_driver
{

/// Fired once per received UDP datagram on the listen port, with the sender's IP address --
/// deliberately not the payload: the camera sends these periodically (roughly once per second)
/// regardless of streaming state, so this is only a liveness/reachability signal, not a message
/// whose content needs parsing (see the class doc comment; the exact meaning of these packets'
/// bytes is not fully understood, but their mere arrival reliably means the camera is up and
/// ARP-reachable).
using CameraStatusCallback = std::function<void(const std::string & camera_ip)>;

/// One persistent UDP socket (SO_REUSEADDR + SO_BINDTODEVICE(interface), bound to
/// (0.0.0.0, listen_port)) that simply reports every datagram it receives via a callback, for as
/// long as run() is executing. Unlike StreamStartProber (which sends-then-waits for one specific
/// reply on a short-lived socket), this socket stays open for the node's entire live-mode
/// lifetime, so it can never miss a status packet the way a narrow post-DHCP probe window can.
class CameraStatusListener
{
public:
  /// `interface` is the SO_BINDTODEVICE target (matches DhcpLiteConfig::interface / the
  /// `interface` ROS2 parameter). `listen_port` matches the `probe_port` ROS2 parameter -- the
  /// camera sends its status packets to/from this same port.
  CameraStatusListener(std::string interface, uint16_t listen_port);
  ~CameraStatusListener();

  CameraStatusListener(const CameraStatusListener &) = delete;
  CameraStatusListener & operator=(const CameraStatusListener &) = delete;

  /// Opens the socket, then blocks: invoking `on_status(sender_ip)` for every datagram received,
  /// until stop() is called from another thread. Intended to run on its own std::thread (see
  /// aether_cam_node). Returns false if the socket could not be opened/configured/bound (the
  /// thread should then exit without calling stop()).
  bool run(CameraStatusCallback on_status);

  /// Signals run()'s loop to exit and unblocks any pending recvfrom(). Safe to call from any
  /// thread.
  void stop();

private:
  std::string interface_;
  uint16_t listen_port_;

  int socket_fd_ = -1;
  std::atomic<bool> running_{false};
};

}  // namespace aether_cam_driver
