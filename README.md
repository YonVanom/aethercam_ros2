<img alt="AEtherCam" src="docs/logo/logo-any.svg" width="380">

# aether_cam_driver

**AEtherCam** ("**A**utomotive **Ether**net **Cam**era") is a ROS2 (rclcpp) driver for VAG
(Volkswagen AG — VW, Audi, etc.) automotive Ethernet cameras: DHCP-lite discovery,
stream-start probing, and per-camera JPEG-over-AVTP (pre-standard, EtherType `0x88B5`)
reassembly, publishing `sensor_msgs/msg/CompressedImage`. Live capture is via libpcap under a
minimal `CAP_NET_RAW` capability (no `sudo` for the whole node); the same code path also replays
a recorded `.pcap`/`.pcapng` file completely offline, with zero privileges.

See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the reverse-engineered wire protocol
(DHCP-lite, status pings, stream-start handshake, AVTP-like frame format). This document covers
the day-to-day prerequisite, build, privilege, and run steps.

## Tested hardware

Verified against camera part number **5Q0 980 546 A**, SW version **0017**, HW version **014**.
Other part numbers/firmware revisions in the same camera family are likely compatible but
unverified — see [`docs/PROTOCOL.md`](docs/PROTOCOL.md) if you need to confirm wire-format
details against a different unit.

## Prerequisite: VLAN subinterfaces (external, not managed by this node)

This node **never creates network interfaces, VLAN subinterfaces, or IP addresses, and never
requires `CAP_NET_ADMIN` in the recommended setup below**. It only opens sockets on interface
names you give it via the `management_interface`/`video_interface` parameters. Standing up those
interfaces is your job, done once, outside the node, with whatever your distro's normal network
configuration tool is (netplan/NetworkManager/systemd-networkd).

These cameras put their management traffic (DHCP-lite, status pings, the stream-start probe) on
one VLAN (73 here), and their video stream on a second VLAN (86 here) — both are real, genuinely
VLAN-tagged on the wire. The camera also appears to expect the host to be reachable at a fixed IP
within its management subnet — `160.48.199.8` for the default `ip_base`/`ip_range_start`/
`ip_range_end` range (`160.48.199.0`, `.10`-`.126`); use that address for the management VLAN's
static IP rather than an arbitrary one in the range.

**Create a subinterface for each VLAN** — the management one with that static IP, and a second
one for video with no IP at all (AVTP is pure L2). Example netplan snippet
(`/etc/netplan/99-aether-cam.yaml`) on `eth0`:

```yaml
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: false
  vlans:
    eth0.73:
      id: 73
      link: eth0
      addresses: [160.48.199.8/24]
    eth0.86:
      id: 86
      link: eth0
```

Apply with `sudo netplan apply`, then confirm both interfaces exist (`ip link show eth0.73`,
`ip link show eth0.86`) before launching the node with
`management_interface:=eth0.73 video_interface:=eth0.86`.

**Why a second subinterface, when the video VLAN needs no IP anyway?** Many NIC drivers (e.g.
Intel `igb`/`e1000e`) do hardware VLAN RX filtering: frames tagged with a VLAN ID that has no
subinterface registered on that NIC are silently dropped before they ever reach the kernel.
Creating `eth0.86` (even IP-less) registers VLAN 86 in the NIC's hardware filter table, so this
traffic gets through without needing promiscuous mode. Check with
`ethtool -k eth0 | grep rx-vlan-filter` if you want to know whether your NIC does this.

**Alternative, if you'd rather not create a second subinterface**: set `video_interface` to the
plain physical interface (e.g. `eth0`) and `promiscuous:=true` instead — raw packet capture on the
physical interface sees every VLAN tag regardless of subinterfaces, and promiscuous mode disables
the hardware VLAN filter that would otherwise drop untagged-for-this-NIC VLANs. This needs
`CAP_NET_ADMIN` in addition to `CAP_NET_RAW` (see Privileges below), and passes the whole link's
traffic up to this node's BPF filter rather than just VLAN 86.

If your camera is instead reachable directly on a physical trunk interface rather than through a
VLAN subinterface at all (i.e. `management_interface` itself should be the physical interface), see
`bpf_filter_override` below.

## Build

```bash
source /opt/ros/humble/setup.bash    # or your ROS2 distro
cd ros2_ws
rosdep install --from-paths src --ignore-src -y    # libpcap-dev, libturbojpeg0-dev, etc.
colcon build --packages-select aether_cam_driver --symlink-install
source install/setup.bash
```

`--symlink-install` is recommended: it makes
`launch/` and `config/` edits take effect without a rebuild. It does **not** change the setcap
story below — see why.

Run tests with `colcon test --packages-select aether_cam_driver` (gtest coverage for
sequence-gap resync, watchdog bounds, EOI-split-across-chunk-boundary, and src-MAC mismatch
rejection — the sample captures have zero natural packet loss, so these are synthetic).

## Privileges: `setcap`, not `sudo` for the whole node

Live capture needs a raw socket (libpcap) and `SO_BINDTODEVICE` (the DHCP-lite responder); both
are covered by the single capability `CAP_NET_RAW` — no `CAP_NET_ADMIN` needed in the recommended
setup (dedicated VLAN subinterfaces for both `management_interface` and `video_interface`, see
above). The physical-interface-plus-`promiscuous:=true` alternative needs `CAP_NET_ADMIN` too.
Rather than running the whole `aether_cam_driver_node` process as root just to get these, grant
the capability directly to the compiled binary:

```bash
./scripts/apply_setcap.sh
```

This resolves `install/aether_cam_driver/lib/aether_cam_driver/aether_cam_driver_node` through
any symlink (`--symlink-install` installs a symlink into `build/`, and a capability set on a
symlink is meaningless — it has to land on the real file), runs
`sudo setcap cap_net_raw+ep <real file>`, and verifies with `getcap`. It auto-detects the
`ros2_ws` directory from its own location, so it works whether you run it from the `ros2_ws`
root or from anywhere else; pass an explicit path (`./scripts/apply_setcap.sh /path/to/ros2_ws`)
to override.

If you're using the physical-interface-plus-`promiscuous:=true` alternative instead of the
recommended dedicated-VLAN-subinterface setup, run
`sudo setcap cap_net_raw,cap_net_admin+ep <real file>` manually instead (same real-file
resolution as above) — `apply_setcap.sh` only grants `cap_net_raw` by default.

**You must re-run this after every rebuild.** A rebuild produces a new inode for the node binary
(true regardless of `--symlink-install`), and Linux file capabilities live on the inode, not the
path — so the capability granted before a rebuild simply doesn't apply to the new binary. There
is no way around re-running it; it is deliberately not wired into `colcon build` or CMake
`install()`, since that would require running plain, unprivileged builds as root.

Offline replay mode (`pcap_replay_file` set) needs **no privileges at all** — `pcap_open_offline`
never opens a raw socket, and the DHCP-lite responder / stream-start prober threads are not even
started in that mode. Skip `apply_setcap.sh` entirely for offline-only use.

## Running

### Offline replay (no hardware, no privileges)

```bash
ros2 launch aether_cam_driver aether_cam.launch.py \
    pcap_replay_file:=/path/to/video.pcap \
    dump_dir:=/tmp/aether_dump \
    exit_on_replay_eof:=true
```

### Live hardware

1. Confirm the VLAN subinterface prerequisite above is done (both `eth0.73` and `eth0.86`).
2. Build, then `./scripts/apply_setcap.sh`.
3. Launch with `management_interface` set to the management VLAN subinterface and
   `video_interface` set to the video VLAN subinterface, and no `pcap_replay_file`:

   ```bash
   ros2 launch aether_cam_driver aether_cam.launch.py \
       management_interface:=eth0.73 video_interface:=eth0.86
   ```

4. Watch the logs for the DISCOVER -> OFFER -> probe -> streaming sequence, then
   `ros2 topic hz /<camera_id>/image_raw/compressed` and `rqt_image_view` for a visual check.
5. If DHCP/probing succeed but no frames ever arrive, try the physical-interface +
   `promiscuous:=true` alternative from the Prerequisite section above. If that doesn't help
   either, the design's assumption that frames are unicast to the host's own MAC may not hold on
   your hardware either — worth a packet capture to check.

All parameters (`management_interface`, `video_interface`, `ethertype`, `bpf_filter_override`,
`promiscuous`, DHCP/probe ports, watchdog bounds, `dump_dir`, etc.) have defaults in
`config/aether_cam_params.yaml` and
can be overridden individually from the command line via the launch file's arguments — see
`launch/aether_cam.launch.py` and run `ros2 launch aether_cam_driver aether_cam.launch.py --show-args`
for the full list.

## Multi-camera topic naming

Multiple cameras can share a single VLAN link; they are demultiplexed purely by Ethernet source
MAC — no per-camera VLAN or IP split is required or supported. Each discovered
camera is published on its own topic:

```
<camera_id>/image_raw/compressed
```

(relative to the node's namespace), where `camera_id` is resolved as:

1. **Static map** — if the discovered MAC appears in the parallel `camera_macs`/`camera_names`
   parameters (configured in `config/aether_cam_params.yaml`, or your own params file), use the
   matching name, e.g.:

   ```yaml
   camera_macs:  ["5c:f8:00:6e:48:aa", "5c:f8:00:6e:48:bb"]
   camera_names: ["front_left", "front_right"]
   ```

   giving topics `front_left/image_raw/compressed` and `front_right/image_raw/compressed`.

2. **Fallback** — otherwise, `mac_<hex>`: lowercase hex of the MAC with no separators (e.g. MAC
   `5c:f8:00:6e:48:aa` -> `mac_5cf8006e48aa`), giving topic `mac_5cf8006e48aa/image_raw/compressed`.

The fallback is deterministic across restarts (unlike a discovery-order or assigned-IP-derived
name, both of which are first-come/session-only under this node's DHCP-lite responder), so a
camera's topic name won't silently swap with another camera's between runs even without any
configuration. `max_cameras` caps how many distinct MACs are tracked at once, defensively.

## Timestamp source parameter

The `timestamp_source` parameter controls how `header.stamp` is set on published
`sensor_msgs/msg/CompressedImage` messages:

- **`"system"`** (default): Uses `this->now()` — the timestamp reflects the time the frame
  completed reassembly and was published. This is always accurate regardless of whether PTP is
  running. **Use this for most applications.**

- **`"avtp"`**: Uses the camera's AVTP frame-start timestamp (offset 12-15, 32-bit BE,
  nanoseconds-within-second) combined with ROS2 clock seconds, with boundary correction.
  This timestamps the frame based on when the camera **captured** it, not when it was received.
  When PTP is running, the camera's clock is synchronized with your host, so the timestamp is
  **approximately 66ms behind real-time** (2 full frame intervals of latency).

> **IMPORTANT:** The AVTP timestamp should only be used when PTP is **enabled and synchronized**.
> Without PTP, the camera's internal clock drifts independently, leading to wildly inconsistent
> timestamps. For detailed explanation, setup instructions, and timing statistics, see
> [`docs/PTP_TIMESTAMP.md`](docs/PTP_TIMESTAMP.md).

## Verifying timestamps: `check_timestamps.py`

The package includes a Python helper script that subscribes to a CompressedImage topic and
prints the delta between `header.stamp` and the ROS wall clock for every frame, then summary
statistics (min/max/mean/stddev, inter-frame interval, effective fps) after N samples:

```bash
ros2 run aether_cam_driver check_timestamps.py [topic] [max_samples]

# Example: 500 samples from a specific camera, then print stats and exit:
ros2 run aether_cam_driver check_timestamps.py /front_left/image_raw/compressed 500
```

The `topic` argument defaults to `/image_raw/compressed` and is auto-completed with
`/image_raw/compressed` if you pass just the camera namespace (e.g. `/front_left`).
If `max_samples` is omitted, it runs forever (Ctrl-C to stop).

A negative delta means the stamp is behind wall clock. With `"system"` mode the delta should be
near zero; with `"avtp"` mode and PTP running, expect around **-66ms** (2 frame intervals — see
[`docs/PTP_TIMESTAMP.md`](docs/PTP_TIMESTAMP.md) for details).

## Uncompressed (raw) image publishing

By default this node only publishes `sensor_msgs/msg/CompressedImage` (JPEG, on
`<camera_id>/image_raw/compressed`) — the camera sends JPEG over the wire, so that's the
zero-copy native format. Set `publish_raw:=true` to additionally decode each frame and publish
`sensor_msgs/msg/Image` (encoding `rgb8`) on `<camera_id>/image_raw`:

```bash
ros2 launch aether_cam_driver aether_cam.launch.py \
    management_interface:=eth0.73 video_interface:=eth0.86 publish_raw:=true
```

Decoding uses libjpeg-turbo (`FASTDCT`). The decode is **skipped entirely when the raw topic has
zero subscribers** (`get_subscription_count() == 0`), so leaving `publish_raw` enabled costs
nothing unless someone is actively subscribed. The `rgb8` encoding is the ROS standard
(see REP-118); `cv_bridge` transparently converts to BGR for OpenCV consumers.



All parameters (`management_interface`, `video_interface`, `ethertype`, `bpf_filter_override`,
`promiscuous`, DHCP/probe ports, watchdog bounds, `dump_dir`, etc.) have defaults in
`config/aether_cam_params.yaml` and can be overridden individually from the command line via
the launch file's arguments — see `launch/aether_cam.launch.py` and run
`ros2 launch aether_cam_driver aether_cam.launch.py --show-args` for the full list.

