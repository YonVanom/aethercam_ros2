// Copyright (c) AEtherCam project contributors.
//
// Implementation of the per-camera JPEG-over-AVTP reassembly state machine declared in
// jpeg_reassembler.hpp. That header's doc comments are authoritative for behavior; see also the
// plan's "Core classes" section (jpeg_reassembler bullet) for the full rationale.
//
// Scope note -- stream_id_unique (header offsets 10-11, the per-camera-unit "unique ID" tail):
// the plan's protocol-reference table says to "learn and validate per discovered camera rather
// than hardcoding globally," but that is deliberately NOT done in this class. Two reasons:
//   1. jpeg_reassembler.hpp's on_packet() doc comment enumerates exactly two per-packet
//      validations -- avtp::validate_constant_fields() and src_mac == stream_id_mac -- and never
//      mentions stream_id_unique. The class also has no member to persist a learned 2-byte value
//      across frames/IDLE periods (every per-frame field is cleared by reset_to_idle()), and
//      headers are out of scope to modify for this change.
//   2. The storage for exactly this fact already exists one layer up:
//      CameraEntry::stream_id_unique_hex (camera_registry.hpp), documented there as "learned from
//      this camera's packets ... empty until the first packet from this camera has been
//      observed." camera_registry.cpp currently leaves it default-empty, deferring population to
//      whatever code first sees a parsed header alongside a CameraEntry -- that is
//      aether_cam_node::handle_packet (not yet written), which has both. Learning/validating
//      stream_id_unique belongs there, not in this per-camera-MAC-only reassembler.
// This class does still enforce the one stream_id check its header contract actually specifies:
// stream_id[0:6] (the MAC part) must equal the packet's real Ethernet source MAC.

#include "aether_cam_driver/jpeg_reassembler.hpp"

#include <utility>

namespace aether_cam_driver
{

namespace
{

/// Reads a big-endian uint32 out of 4 raw bytes. Used only to check for JPEG_SOI_MAGIC at a
/// fixed offset in the still-raw captured packet buffer (i.e. before anything is copied into
/// buffer_).
uint32_t read_be_u32(const uint8_t * p)
{
  return (static_cast<uint32_t>(p[0]) << 24) |
         (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) |
         static_cast<uint32_t>(p[3]);
}

/// The two raw bytes of avtp::JPEG_EOI_MAGIC, big-endian -- derived from the named constant
/// instead of re-hardcoding 0xFF/0xD9, so scan_for_eoi() has exactly one source of truth for
/// what "EOI" means.
constexpr uint8_t kEoiByte0 = static_cast<uint8_t>(avtp::JPEG_EOI_MAGIC >> 8);
constexpr uint8_t kEoiByte1 = static_cast<uint8_t>(avtp::JPEG_EOI_MAGIC & 0xFFu);

}  // namespace

JpegReassembler::JpegReassembler(MacAddress camera_mac, ReassemblerConfig config)
: camera_mac_(camera_mac), config_(config)
{
}

PacketOutcome JpegReassembler::on_packet(
  const uint8_t * data, size_t len, const MacAddress & src_mac,
  std::chrono::steady_clock::time_point arrival_time)
{
  avtp::AvtpHeaderFields hdr;

  // Per on_packet()'s doc comment: parse succeeds, constant fields check out, and src_mac
  // matches stream_id[0:6] -- the free per-packet integrity check the plan calls out. We
  // additionally require that the packet actually contains the `stream_data_length` bytes it
  // claims (len >= PAYLOAD_OFFSET + stream_data_length); without this, a corrupt/short capture
  // could claim more payload than was actually captured and the append below would read past the
  // end of `data`. That specific bound isn't spelled out as its own bullet in the header, but
  // it's the same class of "this packet is not trustworthy" failure as the other constant-field
  // checks, so it shares the same header_ok gate and the same IGNORED/FRAME_DROPPED handling.
  const bool header_ok =
    avtp::parse_avtp_header(data, len, hdr) &&
    avtp::validate_constant_fields(hdr) &&
    hdr.stream_id_mac == src_mac &&
    len >= avtp::PAYLOAD_OFFSET + static_cast<size_t>(hdr.stream_data_length);

  if (!header_ok) {
    if (state_ == ReassemblerState::IDLE) {
      return PacketOutcome::IGNORED;
    }
    abort_frame();
    return PacketOutcome::FRAME_DROPPED;
  }

  const uint8_t * payload = data + avtp::PAYLOAD_OFFSET;
  const size_t payload_len = static_cast<size_t>(hdr.stream_data_length);

  // SOI is read straight from the raw captured buffer at the fixed payload offset (per
  // avtp_frame.hpp: "no scanning needed"), independent of stream_data_length -- guarded by its
  // own bounds check, since header_ok's bound alone (len >= PAYLOAD_OFFSET + stream_data_length)
  // isn't sufficient if stream_data_length happens to be less than 4.
  const bool soi_present =
    len >= avtp::PAYLOAD_OFFSET + sizeof(uint32_t) &&
    read_be_u32(payload) == avtp::JPEG_SOI_MAGIC;
  const bool is_valid_frame_start = avtp::is_frame_start(hdr) && soi_present;

  if (state_ == ReassemblerState::IDLE) {
    if (!is_valid_frame_start) {
      return PacketOutcome::IGNORED;
    }
    begin_frame(hdr, payload, payload_len, arrival_time);
    return PacketOutcome::ACCUMULATING;
  }

  // state_ == ACCUMULATING from here on.

  if (is_valid_frame_start) {
    // A new, independently-valid frame-start packet pre-empts whatever was in progress: abort
    // the stale frame first (increments dropped_frame_count_), then begin the new one. Never
    // silently spliced or wedged.
    abort_frame();
    begin_frame(hdr, payload, payload_len, arrival_time);
    return PacketOutcome::FRAME_DROPPED_NEW_FRAME_STARTED;
  }

  // Continuation packet: the sequence number must be exactly +1 from the last one accepted for
  // this frame (uint8_t arithmetic wraps 255 -> 0 for free). begin_frame() always seeds
  // last_sequence_number_ before this branch is reachable, so the optional is guaranteed engaged
  // here.
  const uint8_t expected_sequence_number = static_cast<uint8_t>(*last_sequence_number_ + 1);
  if (hdr.sequence_number != expected_sequence_number) {
    abort_frame();
    return PacketOutcome::FRAME_DROPPED;
  }

  // Append exactly stream_data_length bytes -- never "the rest of the packet" (which could
  // include Ethernet padding/FCS beyond the camera's own declared payload length).
  buffer_.insert(buffer_.end(), payload, payload + payload_len);
  last_sequence_number_ = hdr.sequence_number;
  ++packets_in_frame_;

  if (packets_in_frame_ > config_.watchdog_max_packets_per_frame) {
    abort_frame();
    return PacketOutcome::FRAME_DROPPED;
  }

  if (scan_for_eoi()) {
    completed_frame_ = std::move(buffer_);
    last_completed_avtp_timestamp_ = current_frame_avtp_timestamp_;
    ++completed_frame_count_;
    // Reset frame-tracking state directly (not abort_frame(), which would also increment
    // dropped_frame_count_ -- this frame succeeded).
    reset_to_idle();
    return PacketOutcome::FRAME_COMPLETE;
  }

  return PacketOutcome::ACCUMULATING;
}

bool JpegReassembler::check_watchdog(std::chrono::steady_clock::time_point now)
{
  if (state_ == ReassemblerState::IDLE) {
    return false;
  }
  if (now - frame_start_time_ < config_.watchdog_timeout) {
    return false;
  }
  abort_frame();
  return true;
}

std::vector<uint8_t> JpegReassembler::take_completed_frame()
{
  // Explicitly clear (rather than relying on unspecified-but-usually-empty move-from state) so a
  // second call before the next FRAME_COMPLETE is guaranteed to return an empty vector, per the
  // doc comment.
  std::vector<uint8_t> result = std::move(completed_frame_);
  completed_frame_.clear();
  return result;
}

uint32_t JpegReassembler::last_completed_avtp_timestamp() const
{
  return last_completed_avtp_timestamp_;
}

ReassemblerState JpegReassembler::state() const
{
  return state_;
}

const MacAddress & JpegReassembler::camera_mac() const
{
  return camera_mac_;
}

uint64_t JpegReassembler::dropped_frame_count() const
{
  return dropped_frame_count_;
}

uint64_t JpegReassembler::completed_frame_count() const
{
  return completed_frame_count_;
}

void JpegReassembler::reset_to_idle()
{
  state_ = ReassemblerState::IDLE;
  buffer_.clear();
  last_sequence_number_.reset();
  packets_in_frame_ = 0;
  frame_start_time_ = std::chrono::steady_clock::time_point{};
  eoi_scan_pos_ = 0;
  current_frame_avtp_timestamp_ = 0;
}

void JpegReassembler::begin_frame(
  const avtp::AvtpHeaderFields & hdr, const uint8_t * frame_payload, size_t frame_payload_len,
  std::chrono::steady_clock::time_point arrival_time)
{
  buffer_.assign(frame_payload, frame_payload + frame_payload_len);
  state_ = ReassemblerState::ACCUMULATING;
  last_sequence_number_ = hdr.sequence_number;
  packets_in_frame_ = 1;
  frame_start_time_ = arrival_time;
  eoi_scan_pos_ = 0;
  current_frame_avtp_timestamp_ = hdr.avtp_timestamp;

  // Deliberately does NOT scan for EOI here: on_packet()'s doc comment lists only ACCUMULATING
  // or IGNORED as outcomes of the IDLE branch (FRAME_COMPLETE is never listed there), and
  // describes the EOI scan only as following a continuation-packet append. A same-packet
  // SOI+EOI single-packet frame is not a case this class needs to handle specially either way:
  // scan_for_eoi()'s lookback (starting from max(eoi_scan_pos_ - 1, 0) == 0 the first time) will
  // still find an EOI that was already present in this initial content once the next packet's
  // scan runs.
}

void JpegReassembler::abort_frame()
{
  if (state_ == ReassemblerState::IDLE) {
    return;
  }
  ++dropped_frame_count_;
  reset_to_idle();
}

bool JpegReassembler::scan_for_eoi()
{
  if (buffer_.empty()) {
    eoi_scan_pos_ = 0;
    return false;
  }

  // 1-byte lookback across the append boundary so an EOI marker split across two packets (its
  // 0xFF landing as the last byte of one packet's payload, 0xD9 as the first byte of the next)
  // is still found. eoi_scan_pos_ is a size_t, so the lookback is written to avoid underflowing
  // past 0 rather than as a literal `eoi_scan_pos_ - 1` (which is well-defined here since it's
  // guarded, but the ternary makes the "clamp to 0" intent explicit).
  const size_t start = eoi_scan_pos_ > 0 ? eoi_scan_pos_ - 1 : 0;
  for (size_t i = start; i + 1 < buffer_.size(); ++i) {
    if (buffer_[i] == kEoiByte0 && buffer_[i + 1] == kEoiByte1) {
      buffer_.resize(i + 2);
      eoi_scan_pos_ = buffer_.size();
      return true;
    }
  }

  eoi_scan_pos_ = buffer_.size();
  return false;
}

}  // namespace aether_cam_driver
