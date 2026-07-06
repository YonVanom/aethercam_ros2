// Copyright (c) AEtherCam project contributors.
//
// gtest coverage for jpeg_reassembler.hpp's per-camera reassembly state machine. Every packet
// sequence below is SYNTHETIC (hand-built via BuildPacket()/BuildFrameStartPacket()/
// BuildContinuationPacket() below) -- deliberately so, per the task: the repo's sample captures
// have zero natural packet loss, so resync/watchdog/EOI-boundary/src-mac-mismatch behavior can
// only be exercised with constructed sequences, not real capture data.
//
// Note on time control: on_packet()/check_watchdog() both take an explicit
// std::chrono::steady_clock::time_point supplied by the caller rather than reading the clock
// internally, so the wall-clock watchdog test below (WallClockWatchdog_AbortsStuckFrame) drives
// fully deterministic, fabricated time points through the public API -- no fake-clock injection
// seam is needed and none was added.

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <initializer_list>
#include <vector>

#include "aether_cam_driver/jpeg_reassembler.hpp"
#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{
namespace
{

/// JPEG SOI + APP0 marker bytes, matching avtp::JPEG_SOI_MAGIC -- prepend to a frame-start
/// packet's payload so the IDLE -> ACCUMULATING transition is accepted.
const std::vector<uint8_t> kSoi = {0xFF, 0xD8, 0xFF, 0xE0};
/// JPEG EOI marker bytes, matching avtp::JPEG_EOI_MAGIC -- append to a frame's final packet's
/// payload so the frame completes.
const std::vector<uint8_t> kEoi = {0xFF, 0xD9};

/// A MAC address with an arbitrary, locally-administered OUI (02:00:00) and a caller-chosen last
/// byte, so distinct test cases can get distinct, obviously-not-equal addresses cheaply.
MacAddress MakeMac(uint8_t last_byte)
{
  return MacAddress{{0x02, 0x00, 0x00, 0x00, 0x00, last_byte}};
}

/// Concatenates several byte buffers into one. Used both to build packet payloads out of named
/// pieces (e.g. Concat({kSoi, {0x01, 0x02}})) and, in assertions, to compute the exact bytes a
/// completed frame is expected to contain.
std::vector<uint8_t> Concat(std::initializer_list<std::vector<uint8_t>> parts)
{
  std::vector<uint8_t> out;
  for (const auto & part : parts) {
    out.insert(out.end(), part.begin(), part.end());
  }
  return out;
}

/// Builds one synthetic AVTP-like packet: a 24-byte header, per avtp_frame.hpp's documented
/// layout, followed by `payload` verbatim. Every constant-checked field (subtype, the two
/// reserved bytes, ps_header) is set to its expected value, and stream_data_length is always set
/// to payload.size(), so callers only need to vary the fields relevant to what they're testing.
std::vector<uint8_t> BuildPacket(
  const MacAddress & stream_id_mac, std::array<uint8_t, avtp::STREAM_ID_UNIQUE_LEN> stream_id_unique,
  uint8_t flags, uint8_t sequence_number, uint32_t avtp_timestamp, uint8_t marker_a,
  uint8_t marker_b, const std::vector<uint8_t> & payload, uint8_t unknown_byte18 = 0x00)
{
  std::vector<uint8_t> pkt(avtp::AVTP_HEADER_LEN + payload.size(), 0);

  pkt[avtp::SUBTYPE_OFFSET] = avtp::SUBTYPE_EXPECTED;
  pkt[avtp::FLAGS_OFFSET] = flags;
  pkt[avtp::SEQUENCE_NUMBER_OFFSET] = sequence_number;
  pkt[avtp::RESERVED_BYTE3_OFFSET] = avtp::RESERVED_BYTE3_EXPECTED;

  std::copy(stream_id_mac.begin(), stream_id_mac.end(), pkt.begin() + avtp::STREAM_ID_MAC_OFFSET);
  std::copy(
    stream_id_unique.begin(), stream_id_unique.end(), pkt.begin() + avtp::STREAM_ID_UNIQUE_OFFSET);

  pkt[avtp::AVTP_TIMESTAMP_OFFSET + 0] = static_cast<uint8_t>((avtp_timestamp >> 24) & 0xFF);
  pkt[avtp::AVTP_TIMESTAMP_OFFSET + 1] = static_cast<uint8_t>((avtp_timestamp >> 16) & 0xFF);
  pkt[avtp::AVTP_TIMESTAMP_OFFSET + 2] = static_cast<uint8_t>((avtp_timestamp >> 8) & 0xFF);
  pkt[avtp::AVTP_TIMESTAMP_OFFSET + 3] = static_cast<uint8_t>(avtp_timestamp & 0xFF);

  pkt[avtp::FRAME_START_MARKER_A_OFFSET] = marker_a;
  pkt[avtp::FRAME_START_MARKER_B_OFFSET] = marker_b;
  pkt[avtp::UNKNOWN_BYTE18_OFFSET] = unknown_byte18;
  pkt[avtp::RESERVED_BYTE19_OFFSET] = avtp::RESERVED_BYTE19_EXPECTED;

  const auto stream_data_length = static_cast<uint16_t>(payload.size());
  pkt[avtp::STREAM_DATA_LENGTH_OFFSET + 0] = static_cast<uint8_t>((stream_data_length >> 8) & 0xFF);
  pkt[avtp::STREAM_DATA_LENGTH_OFFSET + 1] = static_cast<uint8_t>(stream_data_length & 0xFF);

  pkt[avtp::PS_HEADER_OFFSET + 0] = avtp::PS_HEADER_EXPECTED_BYTE0;
  pkt[avtp::PS_HEADER_OFFSET + 1] = avtp::PS_HEADER_EXPECTED_BYTE1;

  std::copy(payload.begin(), payload.end(), pkt.begin() + avtp::PAYLOAD_OFFSET);
  return pkt;
}

/// A valid frame-start packet: flags/markers set to their documented frame-start values.
/// `payload` must begin with the JPEG SOI marker (kSoi) for the reassembler to actually accept
/// the IDLE -> ACCUMULATING transition -- callers are responsible for that, same as a real
/// camera's wire bytes would need to be.
std::vector<uint8_t> BuildFrameStartPacket(
  const MacAddress & stream_id_mac, std::array<uint8_t, avtp::STREAM_ID_UNIQUE_LEN> stream_id_unique,
  uint8_t sequence_number, uint32_t avtp_timestamp, const std::vector<uint8_t> & payload)
{
  return BuildPacket(
    stream_id_mac, stream_id_unique, avtp::FLAGS_FRAME_START, sequence_number, avtp_timestamp,
    avtp::FRAME_START_MARKER_A_START, avtp::FRAME_START_MARKER_B_START, payload);
}

/// A valid continuation packet: flags=FLAGS_CONTINUATION, avtp_timestamp always zero (matches
/// real captures, where the timestamp field is only meaningful on the frame-start packet).
std::vector<uint8_t> BuildContinuationPacket(
  const MacAddress & stream_id_mac, std::array<uint8_t, avtp::STREAM_ID_UNIQUE_LEN> stream_id_unique,
  uint8_t sequence_number, const std::vector<uint8_t> & payload, uint8_t marker_a = 0x00,
  uint8_t marker_b = 0x00)
{
  return BuildPacket(
    stream_id_mac, stream_id_unique, avtp::FLAGS_CONTINUATION, sequence_number, 0, marker_a,
    marker_b, payload);
}

const MacAddress kCameraMac = MakeMac(0x01);
const std::array<uint8_t, avtp::STREAM_ID_UNIQUE_LEN> kStreamIdUnique{{0x10, 0x08}};

}  // namespace

// -------------------------------------------------------------------------------------------
// (1) Clean multi-packet frame reassembles correctly end-to-end.
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, CleanMultiPacketFrame_ReassemblesExactBytes)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  const std::vector<uint8_t> p0_payload = Concat({kSoi, {0x01, 0x02, 0x03, 0x04}});
  const std::vector<uint8_t> p1_payload = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18};
  const std::vector<uint8_t> p2_payload = {0x21, 0x22, 0x23, 0x24};
  const std::vector<uint8_t> p3_payload = Concat({{0x31, 0x32, 0x33}, kEoi});

  const auto p0 = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 10, 0x1000, p0_payload);
  const auto p1 = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 11, p1_payload);
  const auto p2 = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 12, p2_payload);
  const auto p3 = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 13, p3_payload);

  EXPECT_EQ(reassembler.on_packet(p0.data(), p0.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.state(), ReassemblerState::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(p1.data(), p1.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(p2.data(), p2.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(p3.data(), p3.size(), kCameraMac, now), PacketOutcome::FRAME_COMPLETE);

  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.completed_frame_count(), 1u);
  EXPECT_EQ(reassembler.dropped_frame_count(), 0u);
  EXPECT_EQ(reassembler.last_completed_avtp_timestamp(), 0x1000u);

  const std::vector<uint8_t> expected = Concat({p0_payload, p1_payload, p2_payload, p3_payload});
  EXPECT_EQ(reassembler.take_completed_frame(), expected);
  // "Calling this again before the next FRAME_COMPLETE returns an empty vector."
  EXPECT_TRUE(reassembler.take_completed_frame().empty());
}

// -------------------------------------------------------------------------------------------
// (2) A sequence-number gap mid-frame drops the frame and the state machine cleanly resyncs.
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, SequenceGapMidFrame_DropsAndResyncsCleanly)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  const auto start = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 50, 0x2000, Concat({kSoi, {0x01}}));
  const auto cont_ok = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 51, {0x02});
  // Skips 52 entirely -- neither +1 nor the 255->0 wrap.
  const auto cont_gap = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 53, {0x03});

  EXPECT_EQ(reassembler.on_packet(start.data(), start.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(cont_ok.data(), cont_ok.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(cont_gap.data(), cont_gap.size(), kCameraMac, now), PacketOutcome::FRAME_DROPPED);

  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);

  // Clean resync: an entirely separate, valid frame-start/continuation/EOI sequence (with its
  // own, unrelated sequence-number range) completes normally afterwards, with no leftover state
  // from the dropped frame.
  const std::vector<uint8_t> start2_payload = Concat({kSoi, {0xaa}});
  const std::vector<uint8_t> final2_payload = Concat({{0xbb}, kEoi});
  const auto start2 = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x3000, start2_payload);
  const auto final2 = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 1, final2_payload);

  EXPECT_EQ(reassembler.on_packet(start2.data(), start2.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);
  EXPECT_EQ(reassembler.on_packet(final2.data(), final2.size(), kCameraMac, now), PacketOutcome::FRAME_COMPLETE);

  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.completed_frame_count(), 1u);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);  // unchanged from the earlier drop
  EXPECT_EQ(reassembler.last_completed_avtp_timestamp(), 0x3000u);

  const std::vector<uint8_t> expected2 = Concat({start2_payload, final2_payload});
  EXPECT_EQ(reassembler.take_completed_frame(), expected2);
}

// -------------------------------------------------------------------------------------------
// (3) watchdog_max_packets_per_frame aborts a frame that never reaches EOI.
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, PacketCountWatchdog_AbortsFrameThatNeverReachesEoi)
{
  ReassemblerConfig config;
  config.watchdog_max_packets_per_frame = 4;
  JpegReassembler reassembler(kCameraMac, config);
  const auto now = std::chrono::steady_clock::now();

  const auto start = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x4000, Concat({kSoi, {0x00}}));
  ASSERT_EQ(reassembler.on_packet(start.data(), start.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);

  // Filler payload {0x00, 0x01} can never contain the 0xFF 0xD9 EOI marker (no 0xFF byte at all),
  // so this exercises only the packet-count bound, never the EOI scan. Sequence numbers increment
  // by exactly 1 each time, so this never trips the sequence-gap check either. We don't assert
  // the exact packet index the drop happens at (that's an off-by-one choice the header doesn't
  // pin down -- does the frame-start packet itself count towards the budget?); instead we send
  // comfortably more continuation packets than the configured cap and assert the shape of the
  // whole outcome sequence: all ACCUMULATING, then exactly one FRAME_DROPPED, then (if any
  // packets are left unsent in the loop) nothing else -- and separately confirm follow-on
  // packets are cleanly IGNORED afterwards.
  constexpr int kMaxContinuationsToTry = 10;
  bool saw_drop = false;
  for (int i = 0; i < kMaxContinuationsToTry && !saw_drop; ++i) {
    const auto cont =
      BuildContinuationPacket(kCameraMac, kStreamIdUnique, static_cast<uint8_t>(i + 1), {0x00, 0x01});
    const PacketOutcome outcome = reassembler.on_packet(cont.data(), cont.size(), kCameraMac, now);
    if (outcome == PacketOutcome::FRAME_DROPPED) {
      saw_drop = true;
    } else {
      ASSERT_EQ(outcome, PacketOutcome::ACCUMULATING)
        << "unexpected outcome before the watchdog trips, at continuation index " << i;
    }
  }

  ASSERT_TRUE(saw_drop) << "watchdog_max_packets_per_frame (" << config.watchdog_max_packets_per_frame
                         << ") never tripped within " << kMaxContinuationsToTry << " continuation packets";
  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);

  // The drop must have cleanly reset to IDLE, not left something half-wedged: a further, plain
  // continuation packet (not a valid frame-start) is simply IGNORED.
  const auto trailing = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 99, {0x00, 0x01});
  EXPECT_EQ(reassembler.on_packet(trailing.data(), trailing.size(), kCameraMac, now), PacketOutcome::IGNORED);
}

// -------------------------------------------------------------------------------------------
// (4) The wall-clock watchdog aborts a stuck frame.
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, WallClockWatchdog_AbortsStuckFrame)
{
  ReassemblerConfig config;
  config.watchdog_timeout = std::chrono::milliseconds(100);
  JpegReassembler reassembler(kCameraMac, config);

  // check_watchdog() is documented as a no-op while IDLE, regardless of `now`.
  const auto t0 = std::chrono::steady_clock::time_point(std::chrono::milliseconds(1'000'000));
  EXPECT_FALSE(reassembler.check_watchdog(t0));
  EXPECT_EQ(reassembler.dropped_frame_count(), 0u);

  const auto start = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x5000, Concat({kSoi, {0x00}}));
  ASSERT_EQ(reassembler.on_packet(start.data(), start.size(), kCameraMac, t0), PacketOutcome::ACCUMULATING);

  // Less than watchdog_timeout has elapsed since the frame's first packet: no-op.
  EXPECT_FALSE(reassembler.check_watchdog(t0 + std::chrono::milliseconds(50)));
  EXPECT_EQ(reassembler.state(), ReassemblerState::ACCUMULATING);
  EXPECT_EQ(reassembler.dropped_frame_count(), 0u);

  // Comfortably past watchdog_timeout since the frame's first (and, here, only) packet: aborts.
  EXPECT_TRUE(reassembler.check_watchdog(t0 + std::chrono::milliseconds(150)));
  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);

  // No-op again now that it's back to IDLE.
  EXPECT_FALSE(reassembler.check_watchdog(t0 + std::chrono::milliseconds(200)));
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
}

// -------------------------------------------------------------------------------------------
// (5) An FF D9 EOI marker split exactly across an append-chunk boundary is still found
//     (exercises the 1-byte lookback).
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, EoiMarkerSplitAcrossAppendBoundary_StillFound)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  // The frame-start packet's payload ends with a lone 0xFF as its very last byte -- half of the
  // FF D9 EOI marker.
  const std::vector<uint8_t> start_payload = Concat({kSoi, {0x01, 0x02, 0xFF}});
  const auto start = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x6000, start_payload);
  EXPECT_EQ(reassembler.on_packet(start.data(), start.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);

  // The next packet's payload supplies only the other half (0xD9) as its first byte. A naive
  // "scan only the bytes newly appended by this call" implementation would miss this split
  // marker; the documented 1-byte lookback (re-examining the last previously-scanned byte
  // together with the newly appended ones) is what makes this succeed.
  const std::vector<uint8_t> final_payload = {0xD9};
  const auto final_pkt = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 1, final_payload);
  EXPECT_EQ(
    reassembler.on_packet(final_pkt.data(), final_pkt.size(), kCameraMac, now), PacketOutcome::FRAME_COMPLETE);

  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.completed_frame_count(), 1u);
  const std::vector<uint8_t> expected = Concat({start_payload, final_payload});
  EXPECT_EQ(reassembler.take_completed_frame(), expected);
}

// -------------------------------------------------------------------------------------------
// (6) A packet whose stream_id MAC doesn't match the source MAC passed in is rejected.
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, SrcMacMismatch_RejectedWhileIdle)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  // The packet's own header claims stream_id_mac == kCameraMac, but the src_mac this call
  // reports (as parse_eth_and_vlan() would have read from the real Ethernet source address) is a
  // different MAC entirely.
  const auto pkt = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x7000, Concat({kSoi, {0x00}}));
  const MacAddress mismatched_src_mac = MakeMac(0x99);

  EXPECT_EQ(reassembler.on_packet(pkt.data(), pkt.size(), mismatched_src_mac, now), PacketOutcome::IGNORED);
  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.dropped_frame_count(), 0u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);
}

TEST(JpegReassemblerTest, SrcMacMismatch_DropsInProgressFrameWhileAccumulating)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  const auto start = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x8000, Concat({kSoi, {0x00}}));
  ASSERT_EQ(reassembler.on_packet(start.data(), start.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);

  // A continuation packet whose header still claims stream_id_mac == kCameraMac, but arrives
  // (per the src_mac argument) as if from a different device on the wire.
  const auto cont = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 1, {0x01, 0x02});
  const MacAddress mismatched_src_mac = MakeMac(0x99);

  EXPECT_EQ(reassembler.on_packet(cont.data(), cont.size(), mismatched_src_mac, now), PacketOutcome::FRAME_DROPPED);
  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);
}

// -------------------------------------------------------------------------------------------
// Supplemental coverage beyond the six requested scenarios: cheap, directly documented in the
// header's PacketOutcome/on_packet comments, and exercises the reassembler's other main
// state-machine transition (pre-emption by a new frame-start while already ACCUMULATING).
// -------------------------------------------------------------------------------------------

TEST(JpegReassemblerTest, Supplemental_NonFrameStartPacketWhileIdle_Ignored)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  const auto cont = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 5, {0x01, 0x02});
  EXPECT_EQ(reassembler.on_packet(cont.data(), cont.size(), kCameraMac, now), PacketOutcome::IGNORED);
  EXPECT_EQ(reassembler.state(), ReassemblerState::IDLE);
}

TEST(JpegReassemblerTest, Supplemental_NewFrameStartWhileAccumulating_DropsOldStartsNew)
{
  JpegReassembler reassembler(kCameraMac);
  const auto now = std::chrono::steady_clock::now();

  const auto start1 = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 0, 0x9000, Concat({kSoi, {0x00}}));
  ASSERT_EQ(reassembler.on_packet(start1.data(), start1.size(), kCameraMac, now), PacketOutcome::ACCUMULATING);

  // A second, independent, valid frame-start packet arrives before the first frame ever reached
  // EOI: the stale in-progress frame must be discarded (not silently spliced or wedged), and this
  // packet begins the new one, in the same call.
  const std::vector<uint8_t> start2_payload = Concat({kSoi, {0x11, 0x22}});
  const auto start2 = BuildFrameStartPacket(kCameraMac, kStreamIdUnique, 50, 0xa000, start2_payload);
  EXPECT_EQ(
    reassembler.on_packet(start2.data(), start2.size(), kCameraMac, now),
    PacketOutcome::FRAME_DROPPED_NEW_FRAME_STARTED);
  EXPECT_EQ(reassembler.state(), ReassemblerState::ACCUMULATING);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.completed_frame_count(), 0u);

  // Finish the second frame normally and confirm ONLY its bytes come out -- no leftover splice
  // from the first, discarded frame.
  const std::vector<uint8_t> final2_payload = Concat({{0x33}, kEoi});
  const auto final2 = BuildContinuationPacket(kCameraMac, kStreamIdUnique, 51, final2_payload);
  EXPECT_EQ(reassembler.on_packet(final2.data(), final2.size(), kCameraMac, now), PacketOutcome::FRAME_COMPLETE);
  EXPECT_EQ(reassembler.completed_frame_count(), 1u);
  EXPECT_EQ(reassembler.dropped_frame_count(), 1u);
  EXPECT_EQ(reassembler.last_completed_avtp_timestamp(), 0xa000u);

  const std::vector<uint8_t> expected = Concat({start2_payload, final2_payload});
  EXPECT_EQ(reassembler.take_completed_frame(), expected);
}

}  // namespace aether_cam_driver
