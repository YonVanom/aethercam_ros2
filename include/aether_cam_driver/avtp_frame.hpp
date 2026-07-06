// Copyright (c) AEtherCam project contributors.
//
// Named constants + parsing for the camera's pre-standard AVTP-like wire format (EtherType
// 0x88B5, predates IEEE 1722's registered 0x22F0). See docs/PROTOCOL.md for the full
// field-by-field reference.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{
namespace avtp
{

// ============================================================================
// Ethernet / 802.1Q framing (consumed by parse_eth_and_vlan() below)
// ============================================================================

/// Untagged Ethernet header length: dst(6) + src(6) + ethertype(2).
constexpr size_t ETH_HEADER_LEN_UNTAGGED = 14;
/// 802.1Q-tagged Ethernet header length: untagged(14) + tag (TPID(2) + TCI(2)).
constexpr size_t ETH_HEADER_LEN_TAGGED = 18;
/// 802.1Q TPID value identifying a VLAN tag at Ethernet offset 12.
constexpr uint16_t VLAN_TPID_8021Q = 0x8100;
/// This camera's EtherType. Pre-standard / vendor-specific; predates IEEE 1722's registered
/// 0x22F0. Overridable at runtime via the `ethertype` ROS2 parameter.
constexpr uint16_t DEFAULT_AVTP_ETHERTYPE = 0x88B5;

/// Result of parse_eth_and_vlan(): the decoded Ethernet (+ optional single 802.1Q tag) header,
/// plus the byte offset in the original buffer at which the AVTP-like payload (the 24-byte
/// header table below) begins.
struct EthVlanParseResult
{
  /// False if `data`/`len` were too short to contain a full Ethernet (+ VLAN, if tagged)
  /// header; all other fields are unspecified when false.
  bool valid = false;
  MacAddress dst_mac{};
  MacAddress src_mac{};
  /// True iff an 802.1Q tag (TPID == VLAN_TPID_8021Q) was found at Ethernet offset 12.
  bool vlan_tagged = false;
  /// Raw 16-bit tag control info (priority/DEI/VLAN ID); only meaningful if vlan_tagged.
  uint16_t vlan_tci = 0;
  /// The EtherType *after* the optional VLAN tag (i.e. the inner ethertype for tagged frames).
  uint16_t ethertype = 0;
  /// Offset of the first AVTP header byte: ETH_HEADER_LEN_TAGGED (18) if vlan_tagged,
  /// otherwise ETH_HEADER_LEN_UNTAGGED (14).
  size_t payload_offset = 0;
};

/// Parses the Ethernet header (and, if present, exactly one 802.1Q VLAN tag) at the start of
/// `data` (`len` bytes available). Reads dst/src MAC, checks for the 0x8100 TPID, and sets
/// payload_offset accordingly, so the same parser handles both tagged and untagged delivery
/// regardless of which interface the capture socket is bound to.
EthVlanParseResult parse_eth_and_vlan(const uint8_t * data, size_t len);

// ============================================================================
// AVTP-like 24-byte per-packet header. Offsets are relative to the start of this header, i.e.
// EthVlanParseResult::payload_offset above (right after Ethernet + optional 802.1Q tag).
// Confirmed exactly against TI's avbtp_cm_stream_header_t (sizeof() == 24, avbtp_priv.h).
// ============================================================================

constexpr size_t AVTP_HEADER_LEN = 24;

/// Offset 0: subtype. Constant on every packet from this camera; treat as a validated constant,
/// not a meaningful type tag.
constexpr size_t SUBTYPE_OFFSET = 0;
constexpr uint8_t SUBTYPE_EXPECTED = 0x02;

/// Offset 1: flags. bit7 = SV (always 1). bit0 = TV (timestamp valid): set on the first packet
/// of a frame, clear on every continuation packet -- a 100%-reliable frame-start signal.
constexpr size_t FLAGS_OFFSET = 1;
constexpr uint8_t FLAGS_SV_BIT_MASK = 0x80;
constexpr uint8_t FLAGS_TV_BIT_MASK = 0x01;
/// Full flags byte value on the first packet of a frame (SV=1, TV=1).
constexpr uint8_t FLAGS_FRAME_START = 0x81;
/// Full flags byte value on every continuation packet (SV=1, TV=0).
constexpr uint8_t FLAGS_CONTINUATION = 0x80;

/// Offset 2: sequence number. uint8, increments by 1 per packet (per stream_id), wraps
/// 255 -> 0.
constexpr size_t SEQUENCE_NUMBER_OFFSET = 2;

/// Offset 3: reserved, constant 0x00.
constexpr size_t RESERVED_BYTE3_OFFSET = 3;
constexpr uint8_t RESERVED_BYTE3_EXPECTED = 0x00;

/// Offsets 4-11: stream_id[0:8], split into a 6-byte MAC part and a 2-byte "unique ID" tail.
constexpr size_t STREAM_ID_OFFSET = 4;
constexpr size_t STREAM_ID_LEN = 8;
/// stream_id[0:6] -- equals *this packet's own* Ethernet source MAC, not a hardcoded literal.
/// Gives a free per-packet integrity check and is how multiple cameras sharing one VLAN are
/// demuxed.
constexpr size_t STREAM_ID_MAC_OFFSET = STREAM_ID_OFFSET;  // 4
constexpr size_t STREAM_ID_MAC_LEN = 6;
/// stream_id[6:8] -- 2-byte "unique ID" tail, constant per camera unit. Learn and validate per
/// discovered camera; never hardcode globally.
constexpr size_t STREAM_ID_UNIQUE_OFFSET = STREAM_ID_MAC_OFFSET + STREAM_ID_MAC_LEN;  // 10
constexpr size_t STREAM_ID_UNIQUE_LEN = 2;

/// Offsets 12-15: avtp_timestamp. uint32, big-endian. Real, non-zero, monotonically increasing
/// timestamp on frame-start packets (deltas average ~33.33ms == 30fps); always 0x00000000 on
/// continuation packets. It's nanoseconds within the current second (wraps every ~1 second), not
/// the low 32 bits of a free-running counter. This driver doesn't currently use PTP to resolve
/// the seconds, so this is exposed only as auxiliary/diagnostic data -- header.stamp uses local
/// reassembly-complete time instead.
constexpr size_t AVTP_TIMESTAMP_OFFSET = 12;

/// Offset 16: fragment marker A (repurposes TI's format_info[0]). 0x03 on the frame-start
/// packet, 0x00 on the final (EOI) packet, cycles 0/1/2 on other continuation packets. A
/// second, independent, 100%-reliable frame-start signal.
constexpr size_t FRAME_START_MARKER_A_OFFSET = 16;
constexpr uint8_t FRAME_START_MARKER_A_START = 0x03;
constexpr uint8_t FRAME_START_MARKER_A_END = 0x00;

/// Offset 17: fragment marker B (repurposes TI's format_info[1]). 0xFF on the frame-start
/// packet, 0x00 on every other packet (continuation and end alike). A third, independent,
/// 100%-reliable frame-start signal.
constexpr size_t FRAME_START_MARKER_B_OFFSET = 17;
constexpr uint8_t FRAME_START_MARKER_B_START = 0xFF;
constexpr uint8_t FRAME_START_MARKER_B_OTHER = 0x00;

/// Offset 18: unknown. Variable (0x00, 0x3c-0x43 range observed). Not required for reassembly
/// correctness -- log but don't gate on it.
constexpr size_t UNKNOWN_BYTE18_OFFSET = 18;

/// Offset 19: reserved, constant 0x00.
constexpr size_t RESERVED_BYTE19_OFFSET = 19;
constexpr uint8_t RESERVED_BYTE19_EXPECTED = 0x00;

/// Offsets 20-21: stream_data_length. uint16, big-endian. Exact count of valid payload bytes
/// following the header in *this* packet. Use this instead of "rest of the packet" to avoid
/// ever appending Ethernet padding into a JPEG.
constexpr size_t STREAM_DATA_LENGTH_OFFSET = 20;

/// Offsets 22-23: ps_header, constant 0x00 0x04. Never written by any code path in the TI SDK --
/// a genuine vendor-specific field with no available explanation. Validate as a constant only.
constexpr size_t PS_HEADER_OFFSET = 22;
constexpr size_t PS_HEADER_LEN = 2;
constexpr uint8_t PS_HEADER_EXPECTED_BYTE0 = 0x00;
constexpr uint8_t PS_HEADER_EXPECTED_BYTE1 = 0x04;

/// Offset 24+: payload (JPEG bytes). SOI marker FF D8 FF E0 confirmed at this exact fixed
/// offset on every frame-start packet -- no scanning needed.
constexpr size_t PAYLOAD_OFFSET = AVTP_HEADER_LEN;  // 24

/// JPEG SOI + JFIF APP0 marker bytes (FF D8 FF E0), read as one big-endian uint32 at
/// PAYLOAD_OFFSET to detect a frame-start packet's payload without a byte-by-byte scan.
constexpr uint32_t JPEG_SOI_MAGIC = 0xFFD8FFE0u;
/// JPEG EOI marker bytes (FF D9), read as one big-endian uint16. There is no frame-length
/// field (only the per-*packet* stream_data_length), so EOI must be found by scanning the
/// accumulated buffer -- see jpeg_reassembler.hpp for the bounded (suffix-only) scan.
constexpr uint16_t JPEG_EOI_MAGIC = 0xFFD9u;

/// All fields of one decoded 24-byte AVTP-like header, plus the stream_id split into its two
/// semantically distinct parts for convenience.
struct AvtpHeaderFields
{
  uint8_t subtype = 0;
  uint8_t flags = 0;
  /// (flags & FLAGS_TV_BIT_MASK) != 0.
  bool tv_bit = false;
  uint8_t sequence_number = 0;
  /// stream_id[0:6] -- expected to equal the packet's own Ethernet source MAC.
  MacAddress stream_id_mac{};
  /// stream_id[6:8] -- per-camera-unit "unique ID" tail.
  std::array<uint8_t, STREAM_ID_UNIQUE_LEN> stream_id_unique{};
  uint32_t avtp_timestamp = 0;
  uint8_t frame_start_marker_a = 0;
  uint8_t frame_start_marker_b = 0;
  uint8_t unknown_byte18 = 0;
  uint16_t stream_data_length = 0;
  std::array<uint8_t, PS_HEADER_LEN> ps_header{};
};

/// Parses the AVTP_HEADER_LEN-byte header at the start of `data` (`len` bytes available) into
/// `out`. Performs no validation of expected-constant fields (see validate_constant_fields())
/// and no src-MAC cross-check (that requires the Ethernet header too -- see jpeg_reassembler,
/// which owns that check). Returns false (and leaves `out` unspecified) iff
/// `len < AVTP_HEADER_LEN`.
bool parse_avtp_header(const uint8_t * data, size_t len, AvtpHeaderFields & out);

/// Checks the fields the plan documents as validated-constant-only -- subtype, the two reserved
/// bytes (3, 19), and ps_header -- against their expected values. Deliberately does NOT check
/// stream_id/src-MAC match, sequence continuity, or byte 18 (unknown, logged only): those are
/// jpeg_reassembler's responsibility (per-camera state) or informational-only, respectively.
bool validate_constant_fields(const AvtpHeaderFields & hdr);

/// True iff all three independent frame-start signals agree: TV bit set, fragment marker A ==
/// FRAME_START_MARKER_A_START (0x03), and fragment marker B == FRAME_START_MARKER_B_START
/// (0xFF). Per the plan, frame-start detection requires all three to agree as cheap extra
/// corruption resistance, given they're redundant in every real sample seen. Does NOT check the
/// JPEG SOI magic at the payload -- callers (jpeg_reassembler) additionally require
/// JPEG_SOI_MAGIC at PAYLOAD_OFFSET before transitioning IDLE -> ACCUMULATING.
bool is_frame_start(const AvtpHeaderFields & hdr);

}  // namespace avtp
}  // namespace aether_cam_driver
