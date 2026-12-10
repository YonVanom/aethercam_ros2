// Copyright (c) AEtherCam project contributors.
//
// gtest coverage for avtp_frame.hpp: Ethernet/802.1Q framing (parse_eth_and_vlan) and the
// 24-byte AVTP-like per-packet header (parse_avtp_header / validate_constant_fields /
// is_frame_start).
//
// The two "real packet" fixtures below are lifted byte-for-byte from this repo's video.pcap
// sample capture (classic pcap format: 24-byte global header, magic d4c3b2a1, then a stream of
// 16-byte record-header + data packets). They are packet indices 62 and 63 of that capture --
// the frame-start packet of one complete JPEG frame, immediately followed by its first
// continuation packet -- read directly from the file with a small offline script (24-byte global
// header, then per-record: 16-byte little-endian record header, then `incl_len` bytes of
// payload). Both packets are 802.1Q VLAN-tagged (TPID 0x8100 at Ethernet offset 12) with inner
// EtherType 0x88B5; dst=5c:f8:00:aa:bb:ee (the receiving host, told to the camera by the
// start-stream probe), src=stream_id_mac=94:f2:bb:aa:bb:cc (the one camera in this capture; both MAC addresses are
// replaced by example values),
// stream_id_unique=10:08. Only the first 64 bytes of each (of 1406 and 242 captured bytes
// respectively) are kept -- plenty to cover the 24-byte AVTP header plus enough payload to
// confirm the JPEG SOI marker on the frame-start packet.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

#include "aether_cam_driver/avtp_frame.hpp"
#include "aether_cam_driver/mac_utils.hpp"

namespace aether_cam_driver
{
namespace avtp
{
namespace
{

// ---------------------------------------------------------------------------------------------
// Ground truth fixtures, lifted from video.pcap.
// ---------------------------------------------------------------------------------------------

/// video.pcap packet #62 (first 64 of 1406 captured bytes): the frame-start packet of one
/// complete JPEG frame. AVTP fields (offsets relative to byte 18, i.e. after the VLAN tag):
/// subtype=0x02, flags=0x81 (TV=1), sequence_number=0xce (206), stream_id=[src MAC][0x10,0x08],
/// avtp_timestamp=0x12b70ae9, marker_a=0x03, marker_b=0xff (all three frame-start signals
/// agree), unknown_byte18=0xd8, stream_data_length=0x0554 (1364), ps_header=[0x00,0x04].
/// Payload begins with the JPEG SOI+APP0 marker (FF D8 FF E0) at the fixed PAYLOAD_OFFSET.
constexpr std::array<uint8_t, 64> kRealFrameStartPacket{{
  0x5c, 0xf8, 0x00, 0xaa, 0xbb, 0xee, 0x94, 0xf2, 0xbb, 0xaa, 0xbb, 0xcc,
  0x81, 0x00, 0xa0, 0x56, 0x88, 0xb5, 0x02, 0x81, 0xce, 0x00, 0x94, 0xf2,
  0xbb, 0xaa, 0xbb, 0xcc, 0x10, 0x08, 0x12, 0xb7, 0x0a, 0xe9, 0x03, 0xff,
  0xd8, 0x00, 0x05, 0x54, 0x00, 0x04, 0xff, 0xd8, 0xff, 0xe0, 0x00, 0x10,
  0x4a, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01,
  0x00, 0x00, 0xff, 0xdb,
}};

/// video.pcap packet #63 (first 64 of 242 captured bytes): the packet immediately following
/// kRealFrameStartPacket -- a continuation of the same frame. flags=0x80 (TV=0),
/// sequence_number=0xcf (207, i.e. prior + 1), avtp_timestamp=0x00000000 (always zero on
/// continuation packets), marker_a=0x00, marker_b=0x00, unknown_byte18=0x35,
/// stream_data_length=0x00c8 (200), ps_header=[0x00,0x04].
constexpr std::array<uint8_t, 64> kRealContinuationPacket{{
  0x5c, 0xf8, 0x00, 0xaa, 0xbb, 0xee, 0x94, 0xf2, 0xbb, 0xaa, 0xbb, 0xcc,
  0x81, 0x00, 0xa0, 0x56, 0x88, 0xb5, 0x02, 0x80, 0xcf, 0x00, 0x94, 0xf2,
  0xbb, 0xaa, 0xbb, 0xcc, 0x10, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x35, 0x00, 0x00, 0xc8, 0x00, 0x04, 0x6b, 0xb3, 0x2f, 0x9d, 0x79, 0xa5,
  0x4b, 0xe7, 0x6f, 0xf3, 0x37, 0xe8, 0x76, 0x07, 0x7e, 0xff, 0x00, 0x3b,
  0x7e, 0x7f, 0x73, 0xce,
}};

constexpr MacAddress kExpectedDstMac{{0x5c, 0xf8, 0x00, 0xaa, 0xbb, 0xee}};
constexpr MacAddress kExpectedSrcMac{{0x94, 0xf2, 0xbb, 0xaa, 0xbb, 0xcc}};
constexpr std::array<uint8_t, STREAM_ID_UNIQUE_LEN> kExpectedStreamIdUnique{{0x10, 0x08}};
constexpr std::array<uint8_t, PS_HEADER_LEN> kExpectedPsHeader{{0x00, 0x04}};

/// A synthetic (hand-built, not captured) *untagged* frame -- exercises the other branch of
/// parse_eth_and_vlan(). 14-byte untagged Ethernet header + 24-byte AVTP header + a 4-byte
/// payload that is exactly the JPEG SOI+APP0 marker (stream_data_length=4). All
/// validate_constant_fields()-checked fields are set to their expected values and all three
/// frame-start signals agree, so this also doubles as an end-to-end "untagged delivery works
/// too" check (per avtp_frame.hpp's rationale: libpcap does not auto-strip tags, so the same
/// parser must handle both delivery shapes).
constexpr MacAddress kSyntheticDstMac{{0x02, 0x00, 0x00, 0x00, 0x00, 0x01}};
constexpr MacAddress kSyntheticSrcMac{{0x02, 0x00, 0x00, 0x00, 0x00, 0x02}};
constexpr std::array<uint8_t, 42> kSyntheticUntaggedFrame{{
  // Ethernet: dst(6), src(6), ethertype(2) -- no VLAN tag.
  0x02, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02, 0x88, 0xb5,
  // AVTP header (24 bytes): subtype, flags(frame-start), seq, reserved3,
  // stream_id_mac(==src), stream_id_unique, avtp_timestamp(BE), marker_a, marker_b,
  // unknown_byte18, reserved19, stream_data_length(BE, ==4), ps_header.
  0x02, 0x81, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02, 0xab, 0xcd, 0x00, 0x00,
  0x00, 0x01, 0x03, 0xff, 0x00, 0x00, 0x00, 0x04, 0x00, 0x04,
  // Payload (4 bytes): JPEG SOI + APP0.
  0xff, 0xd8, 0xff, 0xe0,
}};

}  // namespace

// ---------------------------------------------------------------------------------------------
// parse_eth_and_vlan()
// ---------------------------------------------------------------------------------------------

TEST(AvtpFrameTest, ParseEthAndVlan_RealFrameStartPacket_VlanTagged)
{
  const EthVlanParseResult result =
    parse_eth_and_vlan(kRealFrameStartPacket.data(), kRealFrameStartPacket.size());

  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.dst_mac, kExpectedDstMac);
  EXPECT_EQ(result.src_mac, kExpectedSrcMac);
  EXPECT_TRUE(result.vlan_tagged);
  EXPECT_EQ(result.vlan_tci, 0xa056);
  EXPECT_EQ(result.ethertype, DEFAULT_AVTP_ETHERTYPE);
  EXPECT_EQ(result.payload_offset, ETH_HEADER_LEN_TAGGED);
}

TEST(AvtpFrameTest, ParseEthAndVlan_RealContinuationPacket_VlanTagged)
{
  const EthVlanParseResult result =
    parse_eth_and_vlan(kRealContinuationPacket.data(), kRealContinuationPacket.size());

  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.dst_mac, kExpectedDstMac);
  EXPECT_EQ(result.src_mac, kExpectedSrcMac);
  EXPECT_TRUE(result.vlan_tagged);
  EXPECT_EQ(result.vlan_tci, 0xa056);
  EXPECT_EQ(result.ethertype, DEFAULT_AVTP_ETHERTYPE);
  EXPECT_EQ(result.payload_offset, ETH_HEADER_LEN_TAGGED);
}

TEST(AvtpFrameTest, ParseEthAndVlan_SyntheticUntaggedFrame)
{
  const EthVlanParseResult result =
    parse_eth_and_vlan(kSyntheticUntaggedFrame.data(), kSyntheticUntaggedFrame.size());

  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.dst_mac, kSyntheticDstMac);
  EXPECT_EQ(result.src_mac, kSyntheticSrcMac);
  EXPECT_FALSE(result.vlan_tagged);
  EXPECT_EQ(result.ethertype, DEFAULT_AVTP_ETHERTYPE);
  EXPECT_EQ(result.payload_offset, ETH_HEADER_LEN_UNTAGGED);

  // Confirm the AVTP header (and its SOI-marked payload) is actually reachable at the offset
  // parse_eth_and_vlan() reported -- i.e. the untagged path locates the same 24-byte header
  // layout the tagged path does, just 4 bytes earlier.
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kSyntheticUntaggedFrame.data() + result.payload_offset,
    kSyntheticUntaggedFrame.size() - result.payload_offset, hdr));
  EXPECT_EQ(hdr.stream_id_mac, kSyntheticSrcMac);
  EXPECT_EQ(hdr.stream_data_length, 4);
  EXPECT_TRUE(validate_constant_fields(hdr));
  EXPECT_TRUE(is_frame_start(hdr));

  const uint8_t * payload =
    kSyntheticUntaggedFrame.data() + result.payload_offset + PAYLOAD_OFFSET;
  EXPECT_EQ(payload[0], 0xff);
  EXPECT_EQ(payload[1], 0xd8);
  EXPECT_EQ(payload[2], 0xff);
  EXPECT_EQ(payload[3], 0xe0);
}

TEST(AvtpFrameTest, ParseEthAndVlan_TooShortForUntaggedHeader_Invalid)
{
  const std::array<uint8_t, 10> too_short{};  // < ETH_HEADER_LEN_UNTAGGED (14)
  const EthVlanParseResult result = parse_eth_and_vlan(too_short.data(), too_short.size());
  EXPECT_FALSE(result.valid);
}

TEST(AvtpFrameTest, ParseEthAndVlan_NullData_Invalid)
{
  const EthVlanParseResult result = parse_eth_and_vlan(nullptr, 0);
  EXPECT_FALSE(result.valid);
}

TEST(AvtpFrameTest, ParseEthAndVlan_TpidPresentButTooShortForTaggedHeader_Invalid)
{
  // The first 17 bytes of the real capture: long enough to see the 0x8100 TPID at offset 12-13
  // (so a correct implementation recognizes "this is going to be a tagged frame") and the TCI at
  // 14-15, but one byte short of the inner ethertype at 16-17 (needs the full
  // ETH_HEADER_LEN_TAGGED == 18 bytes). Per parse_eth_and_vlan()'s doc comment ("False if
  // data/len were too short to contain a full Ethernet (+ VLAN, if tagged) header"), this must
  // be rejected, not silently truncated.
  const EthVlanParseResult result = parse_eth_and_vlan(kRealFrameStartPacket.data(), 17);
  EXPECT_FALSE(result.valid);
}

TEST(AvtpFrameTest, ParseEthAndVlan_ExactlyMinimumUntaggedLength_ValidWithNoPayloadBytes)
{
  // Exactly ETH_HEADER_LEN_UNTAGGED (14) bytes of a frame with no VLAN tag: valid, untagged, zero
  // payload bytes follow (a separate, later parse_avtp_header() call would fail on length --
  // that's covered by ParseAvtpHeader_TooShortBuffer_Rejected below).
  const EthVlanParseResult result = parse_eth_and_vlan(
    kSyntheticUntaggedFrame.data(), ETH_HEADER_LEN_UNTAGGED);
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.vlan_tagged);
  EXPECT_EQ(result.payload_offset, ETH_HEADER_LEN_UNTAGGED);
}

// ---------------------------------------------------------------------------------------------
// parse_avtp_header()
// ---------------------------------------------------------------------------------------------

TEST(AvtpFrameTest, ParseAvtpHeader_RealFrameStartPacket_AllFieldsMatchCapture)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));

  EXPECT_EQ(hdr.subtype, SUBTYPE_EXPECTED);
  EXPECT_EQ(hdr.flags, FLAGS_FRAME_START);
  EXPECT_TRUE(hdr.tv_bit);
  EXPECT_EQ(hdr.sequence_number, 0xce);
  EXPECT_EQ(hdr.stream_id_mac, kExpectedSrcMac);
  EXPECT_EQ(hdr.stream_id_unique, kExpectedStreamIdUnique);
  EXPECT_EQ(hdr.avtp_timestamp, 0x12b70ae9u);
  EXPECT_EQ(hdr.frame_start_marker_a, FRAME_START_MARKER_A_START);
  EXPECT_EQ(hdr.frame_start_marker_b, FRAME_START_MARKER_B_START);
  EXPECT_EQ(hdr.unknown_byte18, 0xd8);
  EXPECT_EQ(hdr.stream_data_length, 1364);
  EXPECT_EQ(hdr.ps_header, kExpectedPsHeader);

  EXPECT_TRUE(validate_constant_fields(hdr));
  EXPECT_TRUE(is_frame_start(hdr));

  const uint8_t * payload =
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED + PAYLOAD_OFFSET;
  const uint32_t soi = (static_cast<uint32_t>(payload[0]) << 24) |
                       (static_cast<uint32_t>(payload[1]) << 16) |
                       (static_cast<uint32_t>(payload[2]) << 8) | static_cast<uint32_t>(payload[3]);
  EXPECT_EQ(soi, JPEG_SOI_MAGIC);
}

TEST(AvtpFrameTest, ParseAvtpHeader_RealContinuationPacket_AllFieldsMatchCapture)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealContinuationPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealContinuationPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));

  EXPECT_EQ(hdr.subtype, SUBTYPE_EXPECTED);
  EXPECT_EQ(hdr.flags, FLAGS_CONTINUATION);
  EXPECT_FALSE(hdr.tv_bit);
  EXPECT_EQ(hdr.sequence_number, 0xcf);
  EXPECT_EQ(hdr.stream_id_mac, kExpectedSrcMac);
  EXPECT_EQ(hdr.stream_id_unique, kExpectedStreamIdUnique);
  EXPECT_EQ(hdr.avtp_timestamp, 0u);
  EXPECT_EQ(hdr.frame_start_marker_a, 0x00);
  EXPECT_EQ(hdr.frame_start_marker_b, 0x00);
  EXPECT_EQ(hdr.unknown_byte18, 0x35);
  EXPECT_EQ(hdr.stream_data_length, 200);
  EXPECT_EQ(hdr.ps_header, kExpectedPsHeader);

  EXPECT_TRUE(validate_constant_fields(hdr));
  EXPECT_FALSE(is_frame_start(hdr));
}

TEST(AvtpFrameTest, ParseAvtpHeader_TooShortBuffer_Rejected)
{
  const std::array<uint8_t, AVTP_HEADER_LEN - 1> too_short{};
  AvtpHeaderFields hdr{};
  EXPECT_FALSE(parse_avtp_header(too_short.data(), too_short.size(), hdr));
}

TEST(AvtpFrameTest, ParseAvtpHeader_NullData_Rejected)
{
  AvtpHeaderFields hdr{};
  EXPECT_FALSE(parse_avtp_header(nullptr, 0, hdr));
}

// ---------------------------------------------------------------------------------------------
// validate_constant_fields() -- valid bytes and deliberately-corrupted bytes.
// ---------------------------------------------------------------------------------------------

TEST(AvtpFrameTest, ValidateConstantFields_RealFrameStartBytes_Valid_Accepted)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_TRUE(validate_constant_fields(hdr));
}

TEST(AvtpFrameTest, ValidateConstantFields_CorruptedSubtype_Rejected)
{
  // Deliberately corrupt a *copy* of the real, ground-truth frame-start bytes: flip subtype from
  // 0x02 to 0x03 (TI's CVF subtype -- a plausible real-world corruption/misconfiguration value,
  // not an arbitrary one).
  auto corrupted = kRealFrameStartPacket;
  corrupted[ETH_HEADER_LEN_TAGGED + SUBTYPE_OFFSET] = 0x03;

  AvtpHeaderFields hdr{};
  ASSERT_TRUE(
    parse_avtp_header(corrupted.data() + ETH_HEADER_LEN_TAGGED, corrupted.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_EQ(hdr.subtype, 0x03);  // parse_avtp_header itself does no validation, just reflects it
  EXPECT_FALSE(validate_constant_fields(hdr));
}

TEST(AvtpFrameTest, ValidateConstantFields_CorruptedPsHeader_Rejected)
{
  auto corrupted = kRealFrameStartPacket;
  corrupted[ETH_HEADER_LEN_TAGGED + PS_HEADER_OFFSET + 1] = 0xaa;  // was 0x04

  AvtpHeaderFields hdr{};
  ASSERT_TRUE(
    parse_avtp_header(corrupted.data() + ETH_HEADER_LEN_TAGGED, corrupted.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_FALSE(validate_constant_fields(hdr));
}

TEST(AvtpFrameTest, ValidateConstantFields_CannotCheckReservedBytes_DocumentedContractGap)
{
  // KNOWN CONTRACT GAP (see the "gaps" note in this suite's accompanying report): avtp_frame.hpp
  // documents validate_constant_fields() as checking "subtype, the two reserved bytes (3, 19),
  // and ps_header" -- but AvtpHeaderFields (the *only* input validate_constant_fields() takes)
  // has no member carrying reserved byte 3 or byte 19's value at all; parse_avtp_header() never
  // copies them into the struct. So corrupting those two wire bytes is structurally unobservable
  // through this function -- validate_constant_fields(hdr) can only ever depend on
  // hdr.subtype/hdr.ps_header. This test pins down that current (contract-inconsistent) behavior
  // so it fails loudly -- rather than this just being a silently-missing check -- if the struct
  // or the doc comment is ever reconciled.
  auto corrupted = kRealFrameStartPacket;
  corrupted[ETH_HEADER_LEN_TAGGED + RESERVED_BYTE3_OFFSET] = 0xff;   // was 0x00
  corrupted[ETH_HEADER_LEN_TAGGED + RESERVED_BYTE19_OFFSET] = 0xff;  // was 0x00

  AvtpHeaderFields hdr{};
  ASSERT_TRUE(
    parse_avtp_header(corrupted.data() + ETH_HEADER_LEN_TAGGED, corrupted.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_TRUE(validate_constant_fields(hdr));
}

// ---------------------------------------------------------------------------------------------
// is_frame_start() -- all three independent signals must agree.
// ---------------------------------------------------------------------------------------------

TEST(AvtpFrameTest, IsFrameStart_AllThreeSignalsAgree_True)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_TRUE(is_frame_start(hdr));
}

TEST(AvtpFrameTest, IsFrameStart_RealContinuationPacket_False)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealContinuationPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealContinuationPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  EXPECT_FALSE(is_frame_start(hdr));
}

TEST(AvtpFrameTest, IsFrameStart_TvBitClear_MarkersOtherwiseCorrect_False)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  hdr.tv_bit = false;
  EXPECT_FALSE(is_frame_start(hdr));
}

TEST(AvtpFrameTest, IsFrameStart_MarkerAWrong_OtherwiseCorrect_False)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  hdr.frame_start_marker_a = FRAME_START_MARKER_A_END;  // 0x00 instead of 0x03
  EXPECT_FALSE(is_frame_start(hdr));
}

TEST(AvtpFrameTest, IsFrameStart_MarkerBWrong_OtherwiseCorrect_False)
{
  AvtpHeaderFields hdr{};
  ASSERT_TRUE(parse_avtp_header(
    kRealFrameStartPacket.data() + ETH_HEADER_LEN_TAGGED,
    kRealFrameStartPacket.size() - ETH_HEADER_LEN_TAGGED, hdr));
  hdr.frame_start_marker_b = FRAME_START_MARKER_B_OTHER;  // 0x00 instead of 0xff
  EXPECT_FALSE(is_frame_start(hdr));
}

}  // namespace avtp
}  // namespace aether_cam_driver
