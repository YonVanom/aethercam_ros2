# AEtherCam Wire Protocol

This describes the wire protocol used by VAG (Volkswagen AG — VW, Audi, etc.) automotive
Ethernet cameras, as implemented by `aether_cam_driver`. 
It was reverse-engineered from packet captures and cross-referenced against Texas
Instruments' Processor SDK Vision (`avbtp` library), whose header layout closely matches.

Verified against camera part number 5Q0 980 546 A, SW version 0017, HW version 014. Other
part numbers/firmware revisions in the same camera family are likely compatible but unverified.
Some field values documented below (e.g. the per-camera `stream_id` unique tail) are noted where
they were only ever observed as a single constant on this specific unit.

A camera goes through four independent wire-level exchanges:

1. [DHCP-lite discovery](#1-dhcp-lite-discovery) — the camera requests an IP.
2. [Camera status ping](#2-camera-status-ping) — the camera periodically announces it's alive.
3. [Stream-start probe](#3-stream-start-probe) — the host tells the camera to start streaming.
4. [AVTP-like video stream](#4-avtp-like-video-stream) — the camera sends JPEG frames.

Corresponding code: `dhcp_lite_responder.hpp`, `camera_status_listener.hpp`,
`stream_start_prober.hpp`, `avtp_frame.hpp`/`jpeg_reassembler.hpp`.

## 1. DHCP-lite discovery

A minimal, BOOTP-flavored DISCOVER/OFFER exchange over UDP (default ports: camera sends DISCOVER
to 10067, host broadcasts OFFER to 10068). Only the fields needed to assign an IP are populated;
the rest of the standard BOOTP layout is left zeroed.

| Offset | Field | Notes |
|---|---|---|
| 0 | op | `0x02` (BOOTREPLY) on the OFFER; not required on the incoming DISCOVER. |
| 1 | htype | `0x01` (Ethernet). |
| 2 | hlen | `0x06`. |
| 4-7 | xid | Transaction ID, echoed verbatim from DISCOVER into OFFER. |
| 16-19 | yiaddr | Offered IP address (OFFER only). |
| 28-33 | chaddr | Client (camera) MAC address. |
| 236-239 | magic cookie | `0x63 0x82 0x53 0x63`. |
| 240-241 | option 53 tag | `0x35 0x01` (DHCP message-type option, length 1). |
| 242 | message type | `0x01` = DISCOVER, `0x02` = OFFER. |
| 243-249 | option 1 | Subnet mask option: `0x01 0x04` then 4 mask bytes (`255.255.255.128` used here). |

IP assignment is first-come, in-memory only (MAC → IP), not persisted across a driver restart.
A camera that already holds an IP from a previous run is recovered via the host's ARP table
instead of re-running DHCP (see `mac_utils::find_mac_via_arp_table()`). A camera also re-sends
DISCOVER on its own after its network stack reinitializes (e.g. a brief link drop) even though
its IP doesn't change; the driver treats that repeat DISCOVER as a signal it is no longer
actually streaming, so its next status ping (see §2) triggers a fresh stream-start probe sooner
than it otherwise would.

## 2. Camera status ping

Once configured, the camera sends a UDP datagram to the host on the probe port (default 30456)
every 2 seconds exactly (measured directly from capture timestamps), as status telemetry. This
driver doesn't currently parse the body below; it only uses each ping's arrival as a
liveness/reachability signal. If the camera isn't currently known to be streaming -- either it
never has, or no AVTP packet from it has arrived recently (it went quiet, e.g. a dropped
connection) -- the driver (re-)issues the stream-start probe below, subject to a per-camera
cooldown so pings don't queue a fresh attempt faster than one can actually complete; while it's
actively streaming, further pings don't trigger anything.

This ping and the stream-start probe (§3) share the same framing: a 24-byte fixed envelope
followed by a Protocol Buffers-encoded body. This was confirmed directly -- feeding a captured
payload's bytes from offset 24 onward to `protoc --decode_raw` parses cleanly with no schema
needed. The camera's firmware (`app_data`) independently confirms this: it embeds a
statically-linked `protobuf-lite` runtime plus generated message/enum names under a
`bmw.fas.camera` package (e.g. `net.MACAddress`, matching the probe body in §3), so this isn't a
coincidental byte pattern. No `.proto` schema has been recovered, so field/message names below are
inferred from context, not authoritative.

**Envelope** (bytes 0-23, shared with §3):

| Offset | Field | Notes |
|---|---|---|
| 0-3 | total_length | Big-endian `uint32`, this message's own total length (envelope + body). |
| 7 | result code | `0x00` marks a command/request (a host-initiated probe, or the camera's own unsolicited status ping); only the camera's reply to a command sets this to `0x01` (accepted) or `0x02` (rejected). |
| 15 | message kind | `0x4e` on a status ping, `0x4c` on a probe/probe reply. |
| 19 | destination octet | The last IP octet of this message's intended recipient, at the moment the sender composed it -- for a command request or the status ping, this is simply the real destination (e.g. `0x0b` for a probe sent to a camera at `x.x.x.11`, or `0x06` for a ping sent to a host at `x.x.x.6`). A command's reply doesn't recompute this: the camera echoes back the exact byte its request carried (that request's destination, i.e. the camera's own octet), so in a reply this reads as the reply's *source* octet instead. |
| all other bytes | reserved | `0x00` in every sample seen. |

**Body** (protobuf, offset 24 onward):

```
repeated StatusEntry entry = 1;
uint32 camera_id_octet = 2;    // this camera's own assigned IP's last octet -- unrelated to the
                                // envelope's own destination-octet byte (19), which holds the
                                // host's octet here, not the camera's

message StatusEntry {
  uint32 type_id = 1;   // observed: 8, 14, 16
  uint32 seq = 2;       // increments by 1 each time this type_id is reported
  Value value = 3;
  uint32 present = 4;   // constant 1
}
message Value {
  uint32 value = 1;
}
```

Confirmed against ~40 samples across 5 captures:

- **`type_id` 14 and 16** are live millisecond counters: `value` increases by exactly 2000 every
  ping, matching the measured 2-second ping interval exactly. The two run independently (different
  phase offset per session), consistent with two separate subsystem uptimes.
- **`type_id` 8** was only seen in a capture starting right at camera power-on: reported once
  (`seq=1`), then repeated verbatim, unchanged, in every later ping -- reads as a one-shot
  boot-latency marker rather than a live counter.

## 3. Stream-start probe

A 49-byte UDP message (24-byte envelope, shared with §2, + 25-byte body), sent by the host to the
camera's IP on the probe port, telling it to begin streaming to this host. The envelope's
destination-octet byte (offset 19) must equal the destination camera's own assigned IP's last
octet; a fixed value there only works for whichever camera happens to hold that address, and is
rejected by every other camera.

**Body** (protobuf, offset 24 onward):

```
uint32 unknown1 = 1;      // constant 0 in every sample seen
MACAddress host_mac = 2;
uint32 unknown2 = 3;      // constant 0 in every sample seen

message MACAddress {
  string mac = 1;   // ASCII, colon-separated, lowercase hex ("xx:xx:xx:xx:xx:xx")
}
```

`host_mac` is this host's own MAC on `management_interface`, telling the camera where to send its
video stream. This message shape matches the `net.MACAddress` type name found among the firmware's
embedded protobuf symbols.

The camera replies with a 24-byte envelope and an empty body -- all information is in the
envelope's result code (offset 7): `0x01` means the stream is starting, `0x02` means rejected
(observed whenever the request's camera ID byte didn't match this camera).

## 4. AVTP-like video stream

Once streaming, JPEG frames arrive as a sequence of Ethernet frames with EtherType `0x88B5`, an
EtherType reserved by IEEE for local experimental protocol development, which likely predates 
IEEE 1722's later-registered `0x22F0` for AVTP. Frames may be delivered 802.1Q VLAN-tagged or 
untagged; the driver detects and handles both transparently (`avtp::parse_eth_and_vlan()`).

Each Ethernet frame carries one 24-byte AVTP-like header (offsets below are relative to the start
of this header, i.e. right after the Ethernet header and optional VLAN tag):

| Offset | Field | Behavior |
|---|---|---|
| 0 | subtype | Constant `0x02`. Not a meaningful type discriminator here — validated as a constant only. |
| 1 | flags | bit7 (SV) always 1. bit0 (TV, "timestamp valid"): 1 on the first packet of a frame, 0 on every continuation packet, used here as a frame-start signal. |
| 2 | sequence number | `uint8`, increments by 1 per packet per stream, wraps `255 → 0`. |
| 3 | reserved | Constant `0x00`. |
| 4-9 | stream_id[0:6] | Equals this packet's own Ethernet source MAC — used here to demultiplex multiple cameras sharing one link. |
| 10-11 | stream_id[6:8] | A 2-byte "unique ID" tail, constant per camera unit; learned and validated per discovered camera. |
| 12-15 | avtp_timestamp | `uint32`, big-endian. A real, monotonically increasing timestamp on frame-start packets (~33.33ms deltas at 30fps); always `0x00000000` on continuation packets. It's nanoseconds within the current second (wraps every ~1 second), not the low 32 bits of a free-running counter. This driver doesn't currently use PTP to resolve the seconds, so this is exposed only as diagnostic data; `header.stamp` uses local reassembly-complete time instead. |
| 16 | fragment marker A | `0x03` on the frame-start packet, `0x00` on the final packet, cycles `0/1/2` on other continuation packets. A second, independent frame-start signal. |
| 17 | fragment marker B | `0xFF` on the frame-start packet, `0x00` on every other packet. A third, independent frame-start signal. |
| 18 | unknown | Variable, not required for reassembly correctness — logged but not gated on. |
| 19 | reserved | Constant `0x00`. |
| 20-21 | stream_data_length | `uint16`, big-endian. Exact count of valid payload bytes following the header in *this* packet — used instead of "rest of the packet" to avoid appending Ethernet padding into a JPEG. |
| 22-23 | ps_header | Constant `0x00 0x04`. Vendor-specific, no available explanation — validated as a constant only. |
| 24+ | payload | JPEG bytes. The SOI+JFIF marker (`FF D8 FF E0`) sits at this exact fixed offset on every frame-start packet — no scanning needed. |

**Frame-start detection** requires all three independent signals to agree (TV bit set, fragment
marker A == `0x03`, fragment marker B == `0xFF`) plus the JPEG SOI magic at the payload offset,
as cheap extra corruption resistance given the signals are redundant on every real frame.

**Frame-end detection**: there is no frame-length field, only the per-packet `stream_data_length`
— the JPEG EOI marker (`FF D9`) is found by scanning the accumulated buffer (bounded to the
newly-appended suffix, not a full rescan).

**Reassembly** is per-camera (keyed by `stream_id_mac`), since each camera maintains its own
independent packet sequence: a sequence-number gap or an unexpected new frame-start mid-frame
aborts the in-progress frame and resyncs, and both a packet-count and a
wall-clock watchdog bound how long an incomplete frame is held, so a single dropped final packet
can't wedge a camera's stream permanently. See `jpeg_reassembler.hpp`.
