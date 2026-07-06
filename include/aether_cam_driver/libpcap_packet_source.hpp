// Copyright (c) AEtherCam project contributors.
//
// IPacketSource implementation backed by libpcap. See the plan's "Core classes" section
// (libpcap_packet_source bullet).

#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include <pcap/pcap.h>

#include "aether_cam_driver/packet_source.hpp"

namespace aether_cam_driver
{

/// IPacketSource backed by libpcap. The same class handles both live capture
/// (pcap_open_live()) and offline replay (pcap_open_offline()) -- pcap_open_offline
/// transparently reads both classic .pcap and .pcapng (libpcap >= 1.5 auto-detects the
/// format). Offline mode needs zero privileges (no raw socket at all), making it a genuinely
/// no-setup testing tool. Not copyable (owns a pcap_t* and a run()/stop() loop).
class LibpcapPacketSource : public IPacketSource
{
public:
  /// Default capture snapshot length (bytes per packet libpcap keeps).
  static constexpr int DEFAULT_SNAPLEN = 65535;
  /// Default pcap_open_live() read timeout, in milliseconds.
  static constexpr int DEFAULT_TO_MS = 100;

  /// Live-capture constructor: opens `interface` via pcap_open_live(interface, snaplen,
  /// promiscuous, to_ms, errbuf). `ethertype` (the `ethertype` ROS2 parameter, default
  /// avtp::DEFAULT_AVTP_ETHERTYPE) is compiled into the default BPF filter (see
  /// default_bpf_filter()) unless `bpf_filter_override` is non-empty (the `bpf_filter_override`
  /// ROS2 parameter, for a custom filter expression). `promiscuous` is the `promiscuous` ROS2
  /// parameter (default false; frames are expected to be unicast to this host's own MAC).
  LibpcapPacketSource(
    std::string interface, uint16_t ethertype, bool promiscuous,
    std::string bpf_filter_override = std::string(), int snaplen = DEFAULT_SNAPLEN,
    int to_ms = DEFAULT_TO_MS);

  /// Offline-replay constructor: opens `replay_file` via pcap_open_offline(). Needs no
  /// privileges. `ethertype`/`bpf_filter_override` behave as in the live constructor (the BPF
  /// filter is still applied to the replayed packets via pcap_compile()/pcap_setfilter()).
  LibpcapPacketSource(
    std::string replay_file, uint16_t ethertype, std::string bpf_filter_override = std::string());

  ~LibpcapPacketSource() override;

  LibpcapPacketSource(const LibpcapPacketSource &) = delete;
  LibpcapPacketSource & operator=(const LibpcapPacketSource &) = delete;

  /// Opens the pcap handle (live or offline per how this instance was constructed), compiles
  /// and installs the BPF filter, then loops (pcap_loop()/pcap_dispatch()) invoking `callback`
  /// per packet until stop() is called or (offline only) EOF is reached. Returns false if the
  /// handle could not be opened or the filter failed to compile/install.
  bool run(const PacketCallback & callback) override;

  /// Signals run()'s loop (pcap_breakloop()) to return as soon as possible. Safe to call from
  /// any thread other than the one blocked in run().
  void stop() override;

  /// True once EOF has been reached (offline mode only; always false in live mode).
  bool at_eof() const override;

  /// True iff this instance was constructed via the offline-replay constructor.
  bool is_offline() const;

private:
  /// Builds the default filter compiled when bpf_filter_override_ is empty: matches `ethertype`
  /// whether or not an 802.1Q VLAN tag is present, since a plain "ether proto <ethertype>" filter
  /// only matches the outer ethertype and misses tagged frames entirely.
  static std::string default_bpf_filter(uint16_t ethertype);

  /// pcap_loop()/pcap_dispatch() callback trampoline; `user` is `this`, cast back to build a
  /// CapturedPacket and invoke the PacketCallback captured for the duration of run().
  static void pcap_dispatch_trampoline(
    unsigned char * user, const struct pcap_pkthdr * header, const unsigned char * bytes);

  std::string interface_;    ///< empty in offline mode
  std::string replay_file_;  ///< empty in live mode
  uint16_t ethertype_;
  bool promiscuous_ = false;
  std::string bpf_filter_override_;
  int snaplen_ = DEFAULT_SNAPLEN;
  int to_ms_ = DEFAULT_TO_MS;
  bool offline_;

  pcap_t * handle_ = nullptr;
  std::atomic<bool> running_{false};
  std::atomic<bool> eof_{false};
  /// Valid only for the duration of a run() call; used by pcap_dispatch_trampoline() to reach
  /// the caller-supplied PacketCallback without changing the static trampoline's signature.
  const PacketCallback * active_callback_ = nullptr;
};

}  // namespace aether_cam_driver
