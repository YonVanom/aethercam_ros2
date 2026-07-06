// Copyright (c) AEtherCam project contributors.
//
// Implements include/aether_cam_driver/libpcap_packet_source.hpp. See the plan's "Core classes"
// section (libpcap_packet_source bullet) for the design this follows.

#include "aether_cam_driver/libpcap_packet_source.hpp"

#include <iomanip>
#include <iostream>
#include <sstream>
#include <utility>

namespace aether_cam_driver
{

LibpcapPacketSource::LibpcapPacketSource(
  std::string interface, uint16_t ethertype, bool promiscuous,
  std::string bpf_filter_override, int snaplen, int to_ms)
: interface_(std::move(interface)),
  ethertype_(ethertype),
  promiscuous_(promiscuous),
  bpf_filter_override_(std::move(bpf_filter_override)),
  snaplen_(snaplen),
  to_ms_(to_ms),
  offline_(false)
{
}

LibpcapPacketSource::LibpcapPacketSource(
  std::string replay_file, uint16_t ethertype, std::string bpf_filter_override)
: replay_file_(std::move(replay_file)),
  ethertype_(ethertype),
  bpf_filter_override_(std::move(bpf_filter_override)),
  offline_(true)
{
}

LibpcapPacketSource::~LibpcapPacketSource()
{
  // Normally already closed at the end of run() -- this is a safety net for the case run() was
  // never called to completion (e.g. destroyed mid-run from another thread after stop()).
  if (handle_ != nullptr) {
    pcap_close(handle_);
    handle_ = nullptr;
  }
}

std::string LibpcapPacketSource::default_bpf_filter(uint16_t ethertype)
{
  // Matches the ethertype whether or not an 802.1Q tag is still present on the wire. A filter of
  // only "ether proto <ethertype>" never matches a tagged frame -- it checks the outer ethertype
  // field, which is 0x8100 (the VLAN TPID) on a tagged frame, not the inner one. Without this,
  // the node would silently discover zero cameras and capture zero frames: no error, just an
  // empty stream. "ether proto <ethertype>" alone still covers the case where the interface is a
  // VLAN subinterface and the kernel has already stripped the tag before delivery.
  std::ostringstream oss;
  oss << "ether proto 0x" << std::hex << std::setw(4) << std::setfill('0')
      << static_cast<unsigned int>(ethertype)
      << " or (vlan and ether proto 0x" << std::hex << std::setw(4) << std::setfill('0')
      << static_cast<unsigned int>(ethertype) << ")";
  return oss.str();
}

void LibpcapPacketSource::pcap_dispatch_trampoline(
  unsigned char * user, const struct pcap_pkthdr * header, const unsigned char * bytes)
{
  auto * self = reinterpret_cast<LibpcapPacketSource *>(user);
  if (self == nullptr || self->active_callback_ == nullptr) {
    return;
  }

  CapturedPacket packet;
  packet.data = bytes;
  // header->caplen (not header->len) is the number of bytes actually present in `bytes`: `len`
  // is the original on-the-wire length and can exceed caplen if a snaplen truncated the packet,
  // in which case only caplen bytes of `bytes` are valid to read. With this project's
  // DEFAULT_SNAPLEN (65535, far larger than any Ethernet frame) the two are equal in practice,
  // but caplen is the only value that's safe in general.
  packet.len = header->caplen;
  packet.capture_time = std::chrono::system_clock::time_point(
    std::chrono::duration_cast<std::chrono::system_clock::duration>(
      std::chrono::seconds(header->ts.tv_sec) + std::chrono::microseconds(header->ts.tv_usec)));

  (*self->active_callback_)(packet);
}

bool LibpcapPacketSource::run(const PacketCallback & callback)
{
  if (running_) {
    // Re-entrant/concurrent run() call on the same instance -- refuse rather than opening a
    // second handle out from under the loop that's already using handle_.
    return false;
  }

  char errbuf[PCAP_ERRBUF_SIZE];
  errbuf[0] = '\0';

  if (offline_) {
    handle_ = pcap_open_offline(replay_file_.c_str(), errbuf);
  } else {
    handle_ = pcap_open_live(interface_.c_str(), snaplen_, promiscuous_ ? 1 : 0, to_ms_, errbuf);
  }

  if (handle_ == nullptr) {
    std::cerr << "aether_cam_driver: LibpcapPacketSource failed to open "
              << (offline_ ? replay_file_ : interface_) << ": " << errbuf << std::endl;
    return false;
  }

  const std::string filter_expr =
    bpf_filter_override_.empty() ? default_bpf_filter(ethertype_) : bpf_filter_override_;

  struct bpf_program program {};
  if (pcap_compile(handle_, &program, filter_expr.c_str(), 1, PCAP_NETMASK_UNKNOWN) != 0) {
    std::cerr << "aether_cam_driver: LibpcapPacketSource failed to compile BPF filter \""
              << filter_expr << "\": " << pcap_geterr(handle_) << std::endl;
    pcap_close(handle_);
    handle_ = nullptr;
    return false;
  }

  const int setfilter_result = pcap_setfilter(handle_, &program);
  pcap_freecode(&program);
  if (setfilter_result != 0) {
    std::cerr << "aether_cam_driver: LibpcapPacketSource failed to install BPF filter \""
              << filter_expr << "\": " << pcap_geterr(handle_) << std::endl;
    pcap_close(handle_);
    handle_ = nullptr;
    return false;
  }

  active_callback_ = &callback;
  eof_ = false;
  running_ = true;

  // A non-positive count means "loop until an error occurs or the source is exhausted". For a
  // live handle, pcap_loop only ever returns via an error (-1) or pcap_breakloop() (-2). For an
  // offline (savefile) handle, it additionally returns 0 once the file is exhausted -- that's
  // the EOF case handled below.
  const int loop_result = pcap_loop(
    handle_, -1, &LibpcapPacketSource::pcap_dispatch_trampoline,
    reinterpret_cast<unsigned char *>(this));

  running_ = false;
  active_callback_ = nullptr;

  if (offline_ && loop_result == 0) {
    // Savefile exhausted normally: the EOF hook for offline replay completion. at_eof() reports
    // this to the caller (e.g. aether_cam_node's capture_thread_main, to act on
    // exit_on_replay_eof).
    eof_ = true;
  }

  pcap_close(handle_);
  handle_ = nullptr;

  // loop_result == -2 (pcap_breakloop(), i.e. stop() was called) and, in offline mode,
  // loop_result == 0 (EOF) are both normal, successful completions of run(). Only a genuine pcap
  // error (-1) is reported as failure.
  return loop_result != -1;
}

void LibpcapPacketSource::stop()
{
  if (handle_ != nullptr) {
    pcap_breakloop(handle_);
  }
}

bool LibpcapPacketSource::at_eof() const
{
  return eof_;
}

bool LibpcapPacketSource::is_offline() const
{
  return offline_;
}

}  // namespace aether_cam_driver
