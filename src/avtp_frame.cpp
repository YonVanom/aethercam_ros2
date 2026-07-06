// Copyright (c) AEtherCam project contributors.
//
// See avtp_frame.hpp for the contract these functions implement, and the plan's "Protocol
// reference" table for the full derivation/evidence behind every offset and constant used here.

#include "aether_cam_driver/avtp_frame.hpp"

#include <cstring>

namespace aether_cam_driver
{
namespace avtp
{

EthVlanParseResult parse_eth_and_vlan(const uint8_t * data, size_t len)
{
  if (data == nullptr || len < ETH_HEADER_LEN_UNTAGGED) {
    return EthVlanParseResult{};  // valid == false, all else unspecified
  }

  // Ethernet header layout: dst_mac(6) src_mac(6) ethertype_or_tpid(2) [tag_tci(2) inner_ethertype(2)]
  EthVlanParseResult result{};
  std::memcpy(result.dst_mac.data(), data + 0, MAC_ADDRESS_LEN);
  std::memcpy(result.src_mac.data(), data + 6, MAC_ADDRESS_LEN);

  const uint16_t ethertype_or_tpid =
    static_cast<uint16_t>((static_cast<uint16_t>(data[12]) << 8) | static_cast<uint16_t>(data[13]));

  if (ethertype_or_tpid == VLAN_TPID_8021Q) {
    if (len < ETH_HEADER_LEN_TAGGED) {
      return EthVlanParseResult{};  // too short to hold the tag + inner ethertype
    }
    result.vlan_tagged = true;
    result.vlan_tci =
      static_cast<uint16_t>((static_cast<uint16_t>(data[14]) << 8) | static_cast<uint16_t>(data[15]));
    result.ethertype =
      static_cast<uint16_t>((static_cast<uint16_t>(data[16]) << 8) | static_cast<uint16_t>(data[17]));
    result.payload_offset = ETH_HEADER_LEN_TAGGED;
  } else {
    result.vlan_tagged = false;
    result.vlan_tci = 0;
    result.ethertype = ethertype_or_tpid;
    result.payload_offset = ETH_HEADER_LEN_UNTAGGED;
  }

  result.valid = true;
  return result;
}

bool parse_avtp_header(const uint8_t * data, size_t len, AvtpHeaderFields & out)
{
  if (data == nullptr || len < AVTP_HEADER_LEN) {
    return false;
  }

  out.subtype = data[SUBTYPE_OFFSET];
  out.flags = data[FLAGS_OFFSET];
  out.tv_bit = (out.flags & FLAGS_TV_BIT_MASK) != 0;
  out.sequence_number = data[SEQUENCE_NUMBER_OFFSET];

  std::memcpy(out.stream_id_mac.data(), data + STREAM_ID_MAC_OFFSET, STREAM_ID_MAC_LEN);
  std::memcpy(out.stream_id_unique.data(), data + STREAM_ID_UNIQUE_OFFSET, STREAM_ID_UNIQUE_LEN);

  out.avtp_timestamp =
    (static_cast<uint32_t>(data[AVTP_TIMESTAMP_OFFSET + 0]) << 24) |
    (static_cast<uint32_t>(data[AVTP_TIMESTAMP_OFFSET + 1]) << 16) |
    (static_cast<uint32_t>(data[AVTP_TIMESTAMP_OFFSET + 2]) << 8) |
    static_cast<uint32_t>(data[AVTP_TIMESTAMP_OFFSET + 3]);

  out.frame_start_marker_a = data[FRAME_START_MARKER_A_OFFSET];
  out.frame_start_marker_b = data[FRAME_START_MARKER_B_OFFSET];
  out.unknown_byte18 = data[UNKNOWN_BYTE18_OFFSET];

  out.stream_data_length = static_cast<uint16_t>(
    (static_cast<uint16_t>(data[STREAM_DATA_LENGTH_OFFSET + 0]) << 8) |
    static_cast<uint16_t>(data[STREAM_DATA_LENGTH_OFFSET + 1]));

  std::memcpy(out.ps_header.data(), data + PS_HEADER_OFFSET, PS_HEADER_LEN);

  return true;
}

bool validate_constant_fields(const AvtpHeaderFields & hdr)
{
  // Deliberately limited to the fields actually retained on AvtpHeaderFields: subtype and
  // ps_header. The two reserved bytes (offsets 3 and 19) are validated-constant-only per the
  // plan, but parse_avtp_header() does not copy their raw values into AvtpHeaderFields (there is
  // no field for them), and this function only receives the parsed struct -- not the original
  // packet bytes -- so they cannot be re-checked here. See this file's header-interpretation
  // note for callers that need byte-3/byte-19 validation too.
  return hdr.subtype == SUBTYPE_EXPECTED &&
         hdr.ps_header[0] == PS_HEADER_EXPECTED_BYTE0 &&
         hdr.ps_header[1] == PS_HEADER_EXPECTED_BYTE1;
}

bool is_frame_start(const AvtpHeaderFields & hdr)
{
  return hdr.tv_bit &&
         hdr.frame_start_marker_a == FRAME_START_MARKER_A_START &&
         hdr.frame_start_marker_b == FRAME_START_MARKER_B_START;
}

}  // namespace avtp
}  // namespace aether_cam_driver
