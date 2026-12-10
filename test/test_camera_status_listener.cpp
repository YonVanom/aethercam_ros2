// Copyright (c) AEtherCam project contributors.
//
// gtest coverage for camera_status_listener.hpp's management-protocol envelope helpers
// (parse_mgmt_envelope / serialize_mgmt_envelope / build_status_ping_ack). No sockets: run()
// itself needs a real interface and is not exercised here.
//
// The ping/ACK fixtures are lifted byte-for-byte (UDP payload only) from the registered_1.pcapng
// sample capture: camera 160.48.199.10:30456 -> OEM host 160.48.199.6:30456 status ping (39
// bytes), followed 0.5ms later by the host's 24-byte ACK. The second ping fixture is from the
// multi_cam.pcapng sample capture (same camera IP, a longer 30-byte body).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>

#include "aether_cam_driver/camera_status_listener.hpp"

namespace aether_cam_driver
{
namespace
{

// ---------------------------------------------------------------------------------------------
// Ground truth fixtures, lifted from sample captures.
// ---------------------------------------------------------------------------------------------

/// registered_1.pcapng: status ping, len=39 result=0 kind=0x4e oct=6 opcode=0, 15-byte body.
constexpr std::array<uint8_t, 39> kRealStatusPing{{
  0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x4e, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00,
  0x0a, 0x0b, 0x08, 0x10, 0x10, 0x01, 0x1a, 0x03, 0x08, 0xcd, 0x1a, 0x20,
  0x01, 0x10, 0x0a,
}};

/// registered_1.pcapng: the OEM host's ACK to kRealStatusPing, len=24 result=1 kind=0x4e oct=6
/// opcode=0, no body.
constexpr std::array<uint8_t, MGMT_ENVELOPE_LEN> kRealStatusPingAck{{
  0x00, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x4e, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00,
}};

/// multi_cam.pcapng: status ping, len=54 result=0 kind=0x4e oct=6 opcode=0, 30-byte body.
constexpr std::array<uint8_t, 54> kRealStatusPingLong{{
  0x00, 0x00, 0x00, 0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x4e, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00,
  0x0a, 0x0c, 0x08, 0x0e, 0x10, 0x24, 0x1a, 0x04, 0x08, 0x87, 0xca, 0x04,
  0x20, 0x01, 0x0a, 0x0c, 0x08, 0x10, 0x10, 0x25, 0x1a, 0x04, 0x08, 0xdd,
  0xc3, 0x04, 0x20, 0x01, 0x10, 0x0a,
}};

/// Synthetic: a ping with non-zero w2/w4/w5, to check every one of them is echoed rather than
/// hard-coded. No body.
constexpr std::array<uint8_t, MGMT_ENVELOPE_LEN> kSyntheticPing{{
  0x00, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00, 0x00, 0x12, 0x34, 0x56, 0x78,
  0x00, 0x00, 0x00, 0x4e, 0x00, 0x00, 0x00, 0x0b, 0xde, 0xad, 0xbe, 0xef,
}};

// ---------------------------------------------------------------------------------------------
// parse_mgmt_envelope / serialize_mgmt_envelope
// ---------------------------------------------------------------------------------------------

TEST(ParseMgmtEnvelope, RealStatusPing)
{
  const std::optional<MgmtEnvelope> env =
    parse_mgmt_envelope(kRealStatusPing.data(), kRealStatusPing.size());
  ASSERT_TRUE(env.has_value());
  EXPECT_EQ(env->length, 39u);
  EXPECT_EQ(env->result, MGMT_RESULT_REQUEST);
  EXPECT_EQ(env->reserved, 0u);
  EXPECT_EQ(env->kind, MGMT_KIND_STATUS_PING);
  EXPECT_EQ(env->dest_octet, 6u);
  EXPECT_EQ(env->opcode, 0u);
}

TEST(ParseMgmtEnvelope, BigEndianWords)
{
  const std::optional<MgmtEnvelope> env =
    parse_mgmt_envelope(kSyntheticPing.data(), kSyntheticPing.size());
  ASSERT_TRUE(env.has_value());
  EXPECT_EQ(env->length, 24u);
  EXPECT_EQ(env->reserved, 0x12345678u);
  EXPECT_EQ(env->dest_octet, 0x0bu);
  EXPECT_EQ(env->opcode, 0xdeadbeefu);
}

TEST(ParseMgmtEnvelope, RejectsShortDatagram)
{
  EXPECT_FALSE(parse_mgmt_envelope(kRealStatusPing.data(), MGMT_ENVELOPE_LEN - 1).has_value());
  EXPECT_FALSE(parse_mgmt_envelope(kRealStatusPing.data(), 0).has_value());
  EXPECT_FALSE(parse_mgmt_envelope(nullptr, kRealStatusPing.size()).has_value());
}

TEST(ParseMgmtEnvelope, RejectsLengthMismatch)
{
  // w0 says 39 bytes; a datagram one byte shorter or longer must be rejected.
  EXPECT_FALSE(parse_mgmt_envelope(kRealStatusPing.data(), kRealStatusPing.size() - 1).has_value());
  std::array<uint8_t, 40> longer{};
  std::copy(kRealStatusPing.begin(), kRealStatusPing.end(), longer.begin());
  EXPECT_FALSE(parse_mgmt_envelope(longer.data(), longer.size()).has_value());
}

TEST(SerializeMgmtEnvelope, RoundTrip)
{
  const std::optional<MgmtEnvelope> env =
    parse_mgmt_envelope(kSyntheticPing.data(), kSyntheticPing.size());
  ASSERT_TRUE(env.has_value());
  EXPECT_EQ(serialize_mgmt_envelope(*env), kSyntheticPing);
}

// ---------------------------------------------------------------------------------------------
// build_status_ping_ack
// ---------------------------------------------------------------------------------------------

TEST(BuildStatusPingAck, MatchesRealOemAck)
{
  const auto ack = build_status_ping_ack(kRealStatusPing.data(), kRealStatusPing.size());
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(*ack, kRealStatusPingAck);
}

TEST(BuildStatusPingAck, LongerBodyGivesSameAck)
{
  // The body is not echoed: the ACK is always a bare 24-byte envelope.
  const auto ack = build_status_ping_ack(kRealStatusPingLong.data(), kRealStatusPingLong.size());
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(*ack, kRealStatusPingAck);
}

TEST(BuildStatusPingAck, EchoesReservedOctetAndOpcode)
{
  const auto ack = build_status_ping_ack(kSyntheticPing.data(), kSyntheticPing.size());
  ASSERT_TRUE(ack.has_value());
  const std::optional<MgmtEnvelope> env = parse_mgmt_envelope(ack->data(), ack->size());
  ASSERT_TRUE(env.has_value());
  EXPECT_EQ(env->length, MGMT_ENVELOPE_LEN);
  EXPECT_EQ(env->result, MGMT_RESULT_SUCCESS);
  EXPECT_EQ(env->reserved, 0x12345678u);
  EXPECT_EQ(env->kind, MGMT_KIND_STATUS_PING);
  EXPECT_EQ(env->dest_octet, 0x0bu);
  EXPECT_EQ(env->opcode, 0xdeadbeefu);
}

TEST(BuildStatusPingAck, NoAckForReplies)
{
  // A success reply (result 1) or error reply (result 2) is never answered -- only requests are.
  EXPECT_FALSE(
    build_status_ping_ack(kRealStatusPingAck.data(), kRealStatusPingAck.size()).has_value());
  std::array<uint8_t, 39> error_reply = kRealStatusPing;
  error_reply[7] = static_cast<uint8_t>(MGMT_RESULT_ERROR);
  EXPECT_FALSE(build_status_ping_ack(error_reply.data(), error_reply.size()).has_value());
}

TEST(BuildStatusPingAck, NoAckForOtherKinds)
{
  // Same envelope but kind 0x4c (command): not a status ping.
  std::array<uint8_t, 39> command = kRealStatusPing;
  command[15] = static_cast<uint8_t>(MGMT_KIND_COMMAND);
  EXPECT_FALSE(build_status_ping_ack(command.data(), command.size()).has_value());
}

TEST(BuildStatusPingAck, NoAckForMalformed)
{
  EXPECT_FALSE(build_status_ping_ack(kRealStatusPing.data(), MGMT_ENVELOPE_LEN - 1).has_value());
  EXPECT_FALSE(
    build_status_ping_ack(kRealStatusPing.data(), kRealStatusPing.size() - 1).has_value());
  EXPECT_FALSE(build_status_ping_ack(nullptr, 0).has_value());
}

}  // namespace
}  // namespace aether_cam_driver
