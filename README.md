<img alt="AEtherCam" src="docs/logo/logo-any.svg" width="380">

# aether_cam_driver

**AEtherCam** ("**A**utomotive **Ether**net **Cam**era") is a ROS 2 (rclcpp) driver for
automotive Ethernet cameras of VAG (Volkswagen AG: VW, Audi and other brands). The driver:

- gives each camera an IP address with DHCP-lite (a reduced form of DHCP),
- tells each camera to start its video stream,
- reassembles the JPEG frames from the video packets (EtherType `0x88B5`), one stream for each
  camera,
- publishes each frame as `sensor_msgs/msg/CompressedImage`.

The driver captures live packets with libpcap. It needs only the `CAP_NET_RAW` capability (a Linux permission for
raw network access), not `sudo`. It can also replay a recorded `.pcap` or `.pcapng` file. Replay needs no privileges.

[`docs/PROTOCOL.md`](docs/PROTOCOL.md) describes the wire protocol. This README tells you how to
set up the network, build the driver and run it.

## Warning

The camera has a web interface at `http://<camera IP address>/`. **Do not click
`Enter Bootloader`.** If you click it, the camera goes into the bootloader and does not operate.
A power cycle does not repair it. To repair the camera, you must install the firmware again. This
driver cannot install firmware.

## Tested hardware

Camera part number **5Q0 980 546 A**. Other part numbers are not tested.

## Network setup

The driver does not create network interfaces and does not set IP addresses. Set up the
interfaces one time, with the network tool of your system (netplan, NetworkManager or
systemd-networkd).

The camera uses two VLANs. For each VLAN, the host needs a VLAN subinterface: a virtual network
interface that receives the traffic of one VLAN.

| VLAN | Traffic | Host interface |
|---|---|---|
| 73 | Management: DHCP-lite, status pings, stream start, PTP (clock synchronization) | VLAN subinterface with the IP address `160.48.199.6/25` |
| 86 | Video | VLAN subinterface without an IP address |

The host must use the IP address `160.48.199.6`. The camera sends its status pings (a short
message every 2 seconds) only to this address.

Example for netplan (`/etc/netplan/99-aether-cam.yaml`), with the camera on `eth0`:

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
      addresses: [160.48.199.6/25]
    eth0.86:
      id: 86
      link: eth0
```

1. Apply the configuration: `sudo netplan apply`.
2. Make sure that the two interfaces exist: `ip link show eth0.73` and `ip link show eth0.86`.
3. Start the driver with `management_interface:=eth0.73 video_interface:=eth0.86`.

The video subinterface `eth0.86` is necessary also without an IP address. Many network cards
(for example Intel `igb` and `e1000e`) drop frames of a VLAN that has no subinterface. To see if
your card does this, use `ethtool -k eth0 | grep rx-vlan-filter`.

Alternative: set `video_interface:=eth0` and `promiscuous:=true`. The driver then captures the
video from the physical interface in promiscuous mode. In promiscuous mode, the network card
passes all frames to the driver, also the frames for other addresses and VLANs. If libpcap cannot set promiscuous mode with `CAP_NET_RAW`
only, also give `cap_net_admin` (see [Privileges](#privileges)).

## Build

Put the repository in the `src` folder of a ROS 2 workspace, then build:

```bash
source /opt/ros/humble/setup.bash    # or your ROS 2 distribution
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/YonVanom/aethercam_ros2.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select aether_cam_driver --symlink-install
source install/setup.bash
```

With `--symlink-install`, changes to `launch/` and `config/` have an effect without a new build.

To run the unit tests:

```bash
colcon test --packages-select aether_cam_driver --ctest-args -R test_
colcon test-result --verbose
```

The tests check the parser of the video packets and the frame reassembly: sequence gaps, the
watchdog limits, an end marker split across two packets, and packets from the wrong camera.

## Privileges

Live capture needs the `CAP_NET_RAW` capability. Give the capability to the driver binary, not
`sudo` to the whole node. From the workspace folder:

```bash
src/aethercam_ros2/scripts/apply_setcap.sh
```

The script:

1. finds the real file of `install/aether_cam_driver/lib/aether_cam_driver/aether_cam_driver_node`
   (with `--symlink-install` this path is a symbolic link),
2. runs `sudo setcap cap_net_raw+ep` on the real file,
3. shows the result with `getcap`.

The script finds the workspace from its own location (`<workspace>/src/<repository>/scripts`). To
use another workspace, give its path: `apply_setcap.sh /path/to/ros2_ws`.

For the alternative with `promiscuous:=true`, if `cap_net_raw` is not sufficient, give the two
capabilities manually: `sudo setcap cap_net_raw,cap_net_admin+ep <real file>`.

**Run the script again after each build that links the binary again.** Linux removes the
capability when the file changes.

A binary with file capabilities ignores `LD_LIBRARY_PATH`. If the node cannot find the ROS
libraries after `setcap`, build with `--symlink-install` (the binary then contains the path of
the ROS libraries) or add the library folders to `/etc/ld.so.conf.d/`.

Replay of a capture file (`pcap_replay_file`) needs no privileges. In replay mode the driver does
not open network sockets.

## Run

### Replay a capture file

```bash
ros2 launch aether_cam_driver aether_cam.launch.py \
    pcap_replay_file:=/path/to/video.pcapng \
    dump_dir:=/tmp/aether_dump \
    exit_on_replay_eof:=true
```

The driver reads the file as fast as possible. It does not replay the frames at their original
rate.

### Live camera

1. Do the [network setup](#network-setup).
2. Build, then run `apply_setcap.sh` (see [Privileges](#privileges)).
3. Start the driver:

   ```bash
   ros2 launch aether_cam_driver aether_cam.launch.py \
       management_interface:=eth0.73 video_interface:=eth0.86
   ```

4. Look for these log messages, in this order:
   1. `Sent OFFER`: the camera received an IP address.
   2. `isn't currently streaming; queuing a probe`: a status ping came from the camera, and the
      driver sends the stream-start command.
   3. `first complete frame received; streaming confirmed`.
5. Check the frames: `ros2 topic hz /<camera_id>/image_raw/compressed` and `rqt_image_view`.

If the camera gets an IP address but sends no frames:

- Make sure that the host uses `160.48.199.6` on the management VLAN.
- Try the alternative with `promiscuous:=true` (see [Network setup](#network-setup)).
- Record the traffic with a packet capture.

## Parameters

The defaults are in `config/aether_cam_params.yaml`. You can change each parameter as a launch
argument, except `camera_macs` and `camera_names`. To see all launch arguments:
`ros2 launch aether_cam_driver aether_cam.launch.py --show-args`.

| Parameter | Default | Description |
|---|---|---|
| `management_interface` | `""` | Interface for DHCP-lite, status pings and stream start, for example `eth0.73`. Necessary for live mode. |
| `video_interface` | `""` | Interface for the video capture, for example `eth0.86`. Empty: the same as `management_interface`. |
| `pcap_replay_file` | `""` | Capture file to replay. If set, the driver does not use the network. |
| `ethertype` | `0x88B5` | EtherType of the video packets. |
| `bpf_filter_override` | `""` | BPF filter (the packet filter of libpcap) to use in place of the default filter. |
| `promiscuous` | `false` | Capture the video in promiscuous mode. |
| `dhcp_listen_port` | `10067` | UDP port for DHCP-lite DISCOVER. |
| `dhcp_client_port` | `10068` | UDP port for DHCP-lite OFFER. |
| `ip_base` | `"160.48.199.0"` | Network address for the cameras. |
| `ip_range_start` | `10` | First host number for the cameras. |
| `ip_range_end` | `126` | Last host number for the cameras. |
| `probe_port` | `30456` | UDP port for status pings and the stream-start command. |
| `probe_timeout_ms` | `3000` | Time to wait for the reply to a stream-start command. Also the minimum time between two commands to one camera. |
| `stream_liveness_timeout_ms` | `5000` | Time without video packets after which the driver sends a new stream-start command. |
| `ack_status_pings` | `true` | Reply to the status pings of the camera. Without a reply, the camera records error 14 (`PROTO_TIMEOUT`). |
| `camera_macs` | (none) | MAC addresses for fixed camera names. Set only in a parameter file. |
| `camera_names` | (none) | Names for the MAC addresses in `camera_macs`, in the same order. |
| `max_cameras` | `8` | Maximum number of cameras. |
| `watchdog_max_packets_per_frame` | `400` | Maximum number of packets in one frame. |
| `watchdog_timeout_ms` | `500` | Maximum time for one frame. |
| `dump_dir` | `""` | If set, the driver writes each frame as `frame_NNNNN.jpg` in this folder. |
| `exit_on_replay_eof` | `false` | Replay only: stop at the end of the file. |
| `timestamp_source` | `"system"` | `system` or `avtp`. See [Timestamps](#timestamps). |
| `publish_raw` | `false` | Also publish decoded images. See [Decoded images](#decoded-images). |

## Topics and camera names

All cameras can use the same VLAN. The driver identifies each camera by its Ethernet source MAC
address. It publishes each camera on its own topic, relative to the node namespace:

```
<camera_id>/image_raw/compressed
```

The driver sets `camera_id` as follows:

1. If the MAC address is in `camera_macs`, the driver uses the name at the same position in
   `camera_names`. Set the two lists in a parameter file, for example:

   ```yaml
   camera_macs:  ["94:f2:bb:aa:bb:cc", "94:f2:bb:aa:bb:dd"]
   camera_names: ["front_left", "front_right"]
   ```

   The two lists must have the same length. If not, the driver ignores them.

2. If not, `camera_id` is `mac_` and the MAC address in lowercase hexadecimal, without
   separators. Example: MAC `94:f2:bb:aa:bb:cc` gives the topic `mac_94f2bbaabbcc/image_raw/compressed`.

The name does not change when you start the driver again.

## Timestamps

The parameter `timestamp_source` sets `header.stamp` of each image:

- **`system`** (default): the time of the host when the driver completes the frame. Use this
  value for most applications. The frame was recorded earlier: the delay is one frame period
  (about 33 ms) or more.
- **`avtp`**: the time of the camera when its video encoder starts the frame. The camera sends
  only the nanoseconds within the second. The driver adds the seconds of the ROS clock.

Use `avtp` only when the camera clock is synchronized with PTP (Precision Time Protocol). Without PTP, the camera clock has
a different offset after each start of the camera. See
[`docs/PTP_TIMESTAMP.md`](docs/PTP_TIMESTAMP.md) for the PTP setup.

### Check the timestamps

`check_timestamps.py` subscribes to an image topic. For each frame it shows the difference
between `header.stamp` and the time of the host. After the given number of frames, it shows the
statistics and stops:

```bash
ros2 run aether_cam_driver check_timestamps.py /mac_94f2bbaabbcc/image_raw/compressed 500
```

If you give only the camera namespace (for example `/front_left`), the script adds
`/image_raw/compressed`. Without a number of frames, the script runs until you stop it with
Ctrl-C. Give at least 2 frames.

A negative difference means that the stamp is older than the time of the host.

## Decoded images

The driver publishes the JPEG frames as `sensor_msgs/msg/CompressedImage` on
`<camera_id>/image_raw/compressed`. With `publish_raw:=true` it also decodes each frame and
publishes `sensor_msgs/msg/Image` (encoding `rgb8`) on `<camera_id>/image_raw`:

```bash
ros2 launch aether_cam_driver aether_cam.launch.py \
    management_interface:=eth0.73 video_interface:=eth0.86 publish_raw:=true
```

The driver decodes with libjpeg-turbo. It decodes only while the topic `image_raw` has a
subscriber.

## License

GPL-3.0. See [`LICENSE`](LICENSE).
