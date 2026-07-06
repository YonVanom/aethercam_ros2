// Copyright (c) AEtherCam project contributors.
//
// Per-camera JPEG-over-AVTP reassembly state machine. One instance per camera, so multiple
// cameras' streams can never corrupt each other's in-progress state.

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "aether_cam_driver/avtp_frame.hpp"
#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{

/// Per-camera reassembly state.
enum class ReassemblerState
{
  IDLE,          ///< No frame in progress; waiting for a valid frame-start packet.
  ACCUMULATING,  ///< A frame is in progress; buffer_ holds SOI..(so far).
};

/// Outcome of a single on_packet() call.
enum class PacketOutcome
{
  /// The packet was rejected without changing state: constant-field validation failed, the
  /// src-MAC didn't match stream_id[0:6], or (while IDLE) it was not a valid frame-start
  /// packet.
  IGNORED,
  /// The packet was consumed and appended to the in-progress frame; still ACCUMULATING.
  ACCUMULATING,
  /// The packet completed a frame (JPEG_EOI_MAGIC found). take_completed_frame() now holds it;
  /// state is IDLE again.
  FRAME_COMPLETE,
  /// An in-progress frame was aborted and discarded -- mid-frame constant-field validation
  /// failure, a sequence-number gap, or exceeding watchdog_max_packets_per_frame. The packet
  /// that triggered the abort contributed nothing (it is not itself a valid frame-start
  /// packet). State is IDLE again. dropped_frame_count() has been incremented.
  FRAME_DROPPED,
  /// An in-progress frame was aborted specifically because this packet is itself a new, valid
  /// frame-start packet arriving while ACCUMULATING: the stale in-progress frame is discarded
  /// first (dropped_frame_count() increments), then this packet begins the new frame. State is
  /// ACCUMULATING again, for the new frame.
  FRAME_DROPPED_NEW_FRAME_STARTED,
};

/// Tunable bounds guarding against a lost final packet wedging a reassembler forever. Both
/// correspond 1:1 to ROS2 parameters on aether_cam_node.
struct ReassemblerConfig
{
  /// `watchdog_max_packets_per_frame` ROS2 parameter: hard cap on packets accumulated for a
  /// single frame before it is aborted as dropped. Default 400, generous headroom above a
  /// typical frame's packet count.
  size_t watchdog_max_packets_per_frame = 400;
  /// `watchdog_timeout_ms` ROS2 parameter, as a duration: if check_watchdog() is called and
  /// more than this long has elapsed since the in-progress frame's first packet, it is aborted
  /// as dropped. Plan default ~500ms.
  std::chrono::milliseconds watchdog_timeout{500};
};

class JpegReassembler
{
public:
  explicit JpegReassembler(MacAddress camera_mac, ReassemblerConfig config = ReassemblerConfig{});

  /// Feeds one packet's AVTP-like header + payload bytes into the state machine. `data`/`len`
  /// must point at the start of the 24-byte AVTP header (i.e. at
  /// avtp::EthVlanParseResult::payload_offset in the original capture buffer) through the end
  /// of the captured packet. `src_mac` is the packet's Ethernet source MAC, cross-checked
  /// against stream_id[0:6]. `arrival_time` is this packet's local receipt time, used to seed/
  /// check the wall-clock watchdog.
  ///
  /// Behavior (see the plan's jpeg_reassembler bullet for the full rationale):
  ///  - Parses the header (avtp::parse_avtp_header) and validates constant fields
  ///    (avtp::validate_constant_fields) plus src_mac == stream_id_mac. On failure: IGNORED if
  ///    IDLE, else FRAME_DROPPED (abort + reset to IDLE) if ACCUMULATING.
  ///  - If IDLE: requires avtp::is_frame_start(header) AND JPEG_SOI_MAGIC at
  ///    avtp::PAYLOAD_OFFSET to transition to ACCUMULATING; otherwise IGNORED.
  ///  - If ACCUMULATING and this is itself a valid, validated frame-start packet: the
  ///    in-progress frame is aborted (dropped) and this packet starts a new one
  ///    (FRAME_DROPPED_NEW_FRAME_STARTED) -- never silently spliced or wedged.
  ///  - If ACCUMULATING and a continuation packet: a sequence-number gap (anything other than
  ///    +1 or the 255->0 wrap) aborts the frame as dropped (FRAME_DROPPED). Otherwise, exactly
  ///    header.stream_data_length bytes (never "the rest of the packet") are appended.
  ///  - After a successful append, exceeding watchdog_max_packets_per_frame aborts the frame as
  ///    dropped (FRAME_DROPPED).
  ///  - After a successful append that did not trip the packet-count watchdog, the newly
  ///    appended suffix (with a 1-byte lookback across the append boundary, so an EOI marker
  ///    split across two packets is still found) is scanned for JPEG_EOI_MAGIC; if found, the
  ///    frame completes (FRAME_COMPLETE).
  PacketOutcome on_packet(
    const uint8_t * data, size_t len, const MacAddress & src_mac,
    std::chrono::steady_clock::time_point arrival_time);

  /// Call periodically (e.g. from aether_cam_node's wall-timer, once per registered camera)
  /// even when no packets arrive for this camera, so a frame missing its final packet doesn't
  /// wedge the state machine forever. No-op (returns false) if IDLE, or if ACCUMULATING but
  /// less than config.watchdog_timeout has elapsed since the frame's first packet. Returns true
  /// iff it aborted a stalled frame; dropped_frame_count() has then been incremented and state()
  /// is IDLE again.
  bool check_watchdog(std::chrono::steady_clock::time_point now);

  /// Valid only immediately after on_packet() returns FRAME_COMPLETE. Moves the accumulated
  /// JPEG bytes out (SOI through EOI inclusive) and clears internal storage. Calling this
  /// again before the next FRAME_COMPLETE returns an empty vector.
  std::vector<uint8_t> take_completed_frame();

  /// The avtp_timestamp captured from the frame-start packet of the most recently completed
  /// frame. Auxiliary/diagnostic data only, per the plan's "Timestamp handling" scope decision
  /// -- never used to derive header.stamp.
  uint32_t last_completed_avtp_timestamp() const;

  ReassemblerState state() const;
  const MacAddress & camera_mac() const;

  /// Cumulative count of frames aborted (mid-frame validation/sequence failure, packet-count
  /// watchdog, wall-clock watchdog, or pre-emption by a new frame-start) since construction.
  uint64_t dropped_frame_count() const;
  /// Cumulative count of frames successfully completed since construction.
  uint64_t completed_frame_count() const;

private:
  void reset_to_idle();
  void begin_frame(
    const avtp::AvtpHeaderFields & hdr, const uint8_t * frame_payload, size_t frame_payload_len,
    std::chrono::steady_clock::time_point arrival_time);
  /// Marks the in-progress frame as dropped, increments dropped_frame_count_, and resets to
  /// IDLE. No-op if already IDLE.
  void abort_frame();
  /// Scans buffer_ for JPEG_EOI_MAGIC starting from max(eoi_scan_pos_ - 1, 0) (the 1-byte
  /// lookback) and updates eoi_scan_pos_. Returns true iff found (buffer_ is then already
  /// truncated to end just after the EOI marker).
  bool scan_for_eoi();

  MacAddress camera_mac_;
  ReassemblerConfig config_;

  ReassemblerState state_ = ReassemblerState::IDLE;
  std::vector<uint8_t> buffer_;
  std::vector<uint8_t> completed_frame_;
  std::optional<uint8_t> last_sequence_number_;
  size_t packets_in_frame_ = 0;
  std::chrono::steady_clock::time_point frame_start_time_{};
  /// Resume point for the next scan_for_eoi() call (see its doc comment for the lookback rule).
  size_t eoi_scan_pos_ = 0;

  uint32_t current_frame_avtp_timestamp_ = 0;
  uint32_t last_completed_avtp_timestamp_ = 0;

  uint64_t dropped_frame_count_ = 0;
  uint64_t completed_frame_count_ = 0;
};

}  // namespace aether_cam_driver
