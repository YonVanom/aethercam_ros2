# AEtherCam Wire Protocol

This document describes the wire protocol of the VAG (Volkswagen AG: VW, Audi and other brands)
automotive Ethernet camera that `aether_cam_driver` supports.

The information comes from reverse engineering for interoperability: packet captures and an
analysis of the camera's application firmware. It can be incorrect or incomplete. It is provided
as is, without warranty of any kind.

**Status of the information.** The firmware analysis and the captures confirm the statements in
this document, except where a label says otherwise:

- *(capture only)*: seen in captures; not found in the firmware.
- *(not verified)*: confirmed neither by the firmware nor by captures.
- *(name inferred)*: the value or type is confirmed; the name is ours.

Tested camera: part number 5Q0 980 546 A, SW version 0017, HW version 014. Other part numbers and
versions are *(not verified)*.

**Warning.** The camera has a web interface at `http://<camera IP address>/`. **Do not click
`Enter Bootloader`.** If you click it, the camera goes into the bootloader and does not operate.
A power cycle does not repair it. To repair the camera, you must install the firmware again.
`aether_cam_driver` cannot install firmware.

The driver uses four exchanges with the camera:

1. [DHCP-lite discovery](#1-dhcp-lite-discovery): the camera gets an IP address.
2. [Camera status ping](#2-camera-status-ping): the camera reports its errors every 2 seconds.
3. [Stream-start command](#3-stream-start-command): the host tells the camera to start the video.
4. [AVTP-like video stream](#4-avtp-like-video-stream): the camera sends JPEG frames.

The camera also supports other management commands (§2). The driver does not use them.

Code: `dhcp_lite_responder.hpp`, `camera_status_listener.hpp`, `stream_start_prober.hpp`,
`avtp_frame.hpp`, `jpeg_reassembler.hpp`.

## 1. DHCP-lite discovery

The camera gets its IP address with a reduced BOOTP/DHCP exchange over UDP:

1. The camera broadcasts a DISCOVER to port 10067 (source port 10068). It sends the DISCOVER again
   about every 100 ms until it accepts an OFFER.
2. The host broadcasts an OFFER to port 10068.

The camera uses fixed port numbers. The driver makes them parameters.

In the DISCOVER, the transaction ID (xid) is bytes 2 to 5 of the camera's MAC address. The camera
also sets the broadcast flag (`0x8000`) and the server address `160.48.199.6`.

**OFFER** (UDP payload of at least 240 bytes; the bytes not in this table are 0):

| Offset | Field | Value |
|---|---|---|
| 0 | op | `0x02` (BOOTREPLY). Necessary. |
| 1 | htype | `0x01` (Ethernet). The camera does not check it. |
| 2 | hlen | `0x06`. The camera does not check it. |
| 4-7 | xid | The xid of the DISCOVER. Necessary: the camera ignores an OFFER with a different xid. |
| 16-19 | yiaddr | The IP address for the camera. The camera refuses `0.0.0.0`, `255.255.255.255`, the broadcast address of the subnet and `127.x.x.x`. |
| 28-33 | chaddr | The MAC address of the camera. The camera does not check it. |
| 236-239 | magic cookie | `63 82 53 63`. Necessary. |
| 240-242 | option 53 | `35 01 02`: DHCP message type OFFER. Necessary. |
| 243-248 | option 1 | `01 04`, then the subnet mask. Optional. The driver sends `255.255.255.128`. This is also the default of the camera. |
| 249 | end | `0xFF`. Necessary. |

The camera does not keep its IP address. After each start it sends DISCOVER again.

**Driver behaviour.** The driver gives the addresses from `ip_range_start` to `ip_range_end`, in
the order of the requests. It keeps the assignments in memory only. When a status ping comes from
an address that the driver did not give (for example after a restart of the driver), the driver
gets the MAC address of the camera from the ARP table of the host (`find_mac_via_arp_table()` in
`mac_utils.cpp`). When a known camera sends DISCOVER again, the driver marks it as not streaming.

## 2. Camera status ping

The camera sends a status ping every 2 seconds *(capture only: the timer is not found in the
firmware)*. It sends the ping from UDP port 30456 to the fixed address `160.48.199.6`, port 30456.
The host must use this address on the management VLAN.

The ping is a request. The camera waits 1000 ms for a reply. If no reply comes, the camera records
error 14 (`PROTO_TIMEOUT`). The reply is a 24-byte envelope without a body: result `0x01`, and
offsets 8 to 23 the same as in the ping. The driver sends this reply.

The driver also uses each ping as a sign that the camera is present. If the camera is not
streaming, the driver sends the stream-start command (§3). The driver waits at least
`probe_timeout_ms` between two commands to the same IP address. A camera is not streaming when no
video packet came from it for `stream_liveness_timeout_ms`.

### Envelope

All management messages (status ping, commands and their replies) have a 24-byte envelope: six
big-endian `uint32` values. A protobuf body follows the envelope. The names of the envelope fields
are *(name inferred)*.

| Offset | Field | Description |
|---|---|---|
| 0-3 | length | Total length of the message (envelope and body). Must be equal to the UDP payload length. |
| 4-7 | result | `0` = request. `1` = reply, success. `2` = reply, error. The camera ignores other values. |
| 8-11 | (unknown) | `0` in all captures. A reply contains the value of the request. |
| 12-15 | kind | `0x4e` = status ping. `0x4c` = command (stream start and other commands). The camera also accepts the kinds `0x46`, `0x47`, `0x48`, `0x49`, `0x4a` and `0x4d` *(meaning not verified)*. |
| 16-19 | destination octet | The last octet of the IP address of the recipient of the request. A reply contains the value of the request. The camera refuses a request (result `2`) if this value is not the last octet of its own address. |
| 20-23 | opcode | Selects the command in a kind. `0` for the status ping and for stream start. A reply contains the value of the request. Captures also show `0x01`, `0x02`, `0x05`, `0x0e`, `0x11`, `0x16` and `0x17` *(meaning not verified)*. |

### Body of the status ping

The firmware uses protobuf messages. The message and field names below are *(name inferred)*.

```
message StatusPing {
  repeated ErrorInfo error = 1;
  uint32 camera_octet = 2;     // last octet of the camera's own IP address
  // field 3: optional message, not seen in captures
}

message ErrorInfo {
  uint32 error_id = 1;         // error number, see below
  uint32 count = 2;            // how many times the error occurred (not verified)
  Time time = 3;
  ErrorState state = 4;        // enum, values 0 to 2; 1 in all captures (meaning not verified)
}

message Time {
  uint64 value = 1;            // time of the error, in ms (unit not verified)
  // field 2: optional message, not seen in captures
}
```

Each entry is an error from the error memory of the camera. The list can also contain errors that
are no longer active: their count and time do not change from ping to ping.

Error numbers seen in captures, with the names from the error table of the camera:

| `error_id` | Name |
|---|---|
| 8 | `PHY_COUNTER_NOK` |
| 14 | `PROTO_TIMEOUT` |
| 16 | `INSUFFICIENT_PTP_MESSAGING` |

The driver does not read the body.

## 3. Stream-start command

The host sends a command to the IP address of the camera, UDP port 30456: kind `0x4c`, opcode `0`,
result `0`, destination octet = the last octet of the camera's address. The body gives the MAC
address to which the camera sends the video.

**Body** (protobuf; names *(name inferred)*, except `net.MACAddress`, which is in the firmware):

```
message StartStream {
  Framerate framerate = 1;           // enum, necessary; the camera accepts only 0
  net.MACAddress destination = 2;    // necessary
  uint64 ptp_time = 3;               // optional: PTP time of the host, or 0 (see below)
}

message net.MACAddress {
  string mac = 1;   // "xx:xx:xx:xx:xx:xx": 17 characters, hexadecimal digits in lowercase or uppercase
}
```

The driver sends `framerate = 0`, the MAC address of `management_interface` in lowercase and
`ptp_time = 0`. Its command is 49 bytes (24-byte envelope and 25-byte body).

The OEM control unit sends field 3 = 0 in some commands (49 bytes). In other commands field 3
holds the PTP time of the OEM control unit when it sends the command: the seconds in the high
32 bits, the nanoseconds in the low 32 bits *(capture only)*. These commands are 53 to 55 bytes.
The camera does not need this value: it starts the stream also with field 3 = 0.

The camera replies with a 24-byte envelope without a body:

- result `0x01`: the camera starts the stream.
- result `0x02`: error. Possible causes: wrong destination octet or kind, a body that the camera
  cannot read, `framerate` not 0, a MAC address in the wrong format, or the stream cannot start.

The driver checks only for result `0x01`.

## 4. AVTP-like video stream

The camera sends each JPEG frame as a sequence of Ethernet frames with the EtherType `0x88B5`
(the IEEE 802 local experimental EtherType). It sends them to the MAC address from the
stream-start command, with a VLAN tag: VLAN 86, priority 5. A capture on a VLAN subinterface shows
the frames without the tag. The driver accepts frames with one VLAN tag or without a tag
(`parse_eth_and_vlan()` in `avtp_frame.cpp`).

Each Ethernet frame has a 24-byte header after the Ethernet header (and the VLAN tag). The header
is similar to the AVTP header of IEEE 1722; the field names come from it.

| Offset | Field | Description |
|---|---|---|
| 0 | subtype | `0x02`, fixed. Meaning not known. |
| 1 | flags | Bit 7 (SV) is always 1. Bit 0 (TV) is 1 on the first packet of a frame and 0 on all other packets. |
| 2 | sequence number | `uint8`. Increases by 1 for each packet and goes from 255 to 0. It is 0 when the stream starts. |
| 3 | reserved | `0x00` *(capture only)*. |
| 4-9 | stream_id, MAC | The MAC address of the camera: the same as the Ethernet source address. |
| 10-11 | stream_id, tail | `0x10`, then the last octet of the camera's IP address (for example `0x100a` at `160.48.199.10`). The value changes when the camera gets a different address. |
| 12-15 | avtp_timestamp | `uint32`, big-endian. On the first packet of a frame: the camera time in nanoseconds within the current second (0 to 999 999 999). `0` on all other packets. |
| 16 | fragment marker | `0x03` on the first packet. On the next packets a counter: 0, 1, 2, 0, 1, … `0x00` on the last packet. |
| 17 | (unknown) | `0xFF` on the first packet, `0x00` on all other packets. |
| 18 | (unknown) | `0xD8` on the first packet. The JPEG quality on packets with byte 16 = 0. `0` on all other packets. |
| 19 | reserved | `0x00`. |
| 20-21 | stream_data_length | `uint16`, big-endian. The number of payload bytes in this packet. The Ethernet frame can have padding after the payload. |
| 22-23 | ps_header | `0x0004`, fixed. Meaning not known. |
| 24+ | payload | JPEG data. The payload of the first packet starts with `FF D8 FF E0` (JPEG start of image and APP0). |

The last packet of each frame has a payload of 277 bytes: an APP2 segment with vendor data and the
JPEG end marker `FF D9`.

**Timestamp.** The camera reads its clock in software when its video encoder starts a frame. The
exposure of the frame is earlier. When PTP runs, the camera clock follows the PTP grandmaster (see
[`PTP_TIMESTAMP.md`](PTP_TIMESTAMP.md)). Without PTP, the camera clock has a different offset
after each start of the camera. The value increases by about 33.37 ms for each frame (29.97 frames
per second). It goes back to a low value at each new second, and it can jump when PTP corrects
the camera clock.

**Start of a frame.** The driver starts a frame when the TV bit is 1, byte 16 is `0x03`, byte 17
is `0xFF` and the payload starts with `FF D8 FF E0`. The camera sets these values together. The
driver checks all of them to find damaged packets.

**End of a frame.** No field gives the length of a frame. The driver looks for the JPEG end marker
`FF D9` in the new data of each packet.

**Reassembly.** The driver reassembles each camera separately (by the Ethernet source address).
A gap in the sequence number, or a new first packet before the end marker, removes the incomplete
frame. The driver also removes an incomplete frame after `watchdog_max_packets_per_frame` packets
or after `watchdog_timeout_ms`. The driver checks subtype and ps_header. It keeps the stream_id tail
but does not check it. See `jpeg_reassembler.hpp`.
