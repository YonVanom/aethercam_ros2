// Copyright (c) AEtherCam project contributors.
//
// Abstract source of raw captured Ethernet frames, decoupling aether_cam_node from libpcap
// specifically so live capture and offline replay (and any future backend, e.g. AF_PACKET) can
// share one interface. See the plan's "Core classes" section (packet_source /
// libpcap_packet_source bullets).

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace aether_cam_driver
{

/// One captured raw Ethernet frame (dst/src MAC, optional 802.1Q tag, ethertype, AVTP-like
/// payload -- all still to be parsed by avtp::parse_eth_and_vlan()). `data`/`len` point into a
/// buffer owned by the packet source and are valid only for the duration of the PacketCallback
/// invocation that receives them -- copy out anything that must outlive the call.
struct CapturedPacket
{
  const uint8_t * data = nullptr;
  size_t len = 0;
  /// Capture timestamp as reported by the source (pcap_pkthdr::ts for LibpcapPacketSource).
  /// Wall-clock, not steady_clock -- used only for logging/diagnostics; the jpeg_reassembler
  /// watchdog uses a steady_clock reading taken at the point of ingestion instead.
  std::chrono::system_clock::time_point capture_time{};
};

/// Invoked once per captured packet by IPacketSource::run().
using PacketCallback = std::function<void(const CapturedPacket & packet)>;

/// Abstract interface for a source of raw Ethernet frames.
class IPacketSource
{
public:
  virtual ~IPacketSource() = default;

  /// Opens the source if not already open, then invokes `callback` once per captured packet,
  /// blocking the calling thread until stop() is called or the source is exhausted (EOF on an
  /// offline replay file -- never happens for a live source). Returns false if the source could
  /// not be opened (in which case `callback` is never invoked).
  virtual bool run(const PacketCallback & callback) = 0;

  /// Signals run() to return as soon as possible. Safe to call from any thread other than the
  /// one currently blocked inside run().
  virtual void stop() = 0;

  /// True once EOF has been reached in offline replay mode. Always false for a live source.
  virtual bool at_eof() const = 0;
};

}  // namespace aether_cam_driver
