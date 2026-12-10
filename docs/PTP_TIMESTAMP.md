# PTP and AVTP Timestamps

This document tells you how the parameter `timestamp_source` sets the image timestamps, why the
`avtp` source needs PTP, and how to set up PTP.

## Timestamp sources

The parameter `timestamp_source` sets `header.stamp` of each `sensor_msgs/msg/CompressedImage`:

- **`system`** (default): the time of the host when the driver completes the frame. This value
  does not need PTP.
- **`avtp`**: the time of the camera when its video encoder starts the frame. The camera sends
  only the nanoseconds within the second (bytes 12 to 15 of the first packet of the frame, see
  [`PROTOCOL.md`](PROTOCOL.md)). The driver adds the seconds of the ROS clock. If the two values
  are more than 0.5 s apart, the driver corrects the second.

## Why `avtp` needs PTP

The camera has its own clock. Without PTP, this clock has a different offset from the host clock
after each start of the camera. The offset stays almost constant while the camera runs, but its
value is random. The `avtp` stamps are then not related to the host time.

With PTP, the camera clock follows the PTP grandmaster. If the host is the grandmaster, the
`avtp` stamps use the host time.

The `avtp` stamp is the start of the frame in the camera. The driver completes the frame later:

- The last packet of a frame arrives about one frame period (about 33 ms) after the start of the
  frame.
- The host adds more delay. This delay depends on the host.

Example from one setup, with PTP, 100 frames: mean difference −66 ms, standard deviation 18.6 ms
*(not verified on other setups)*.

## Set up PTP

The host is the PTP grandmaster on the management VLAN (VLAN 73). These steps use linuxptp with
software timestamps: the PTP time is the system clock of the host.

1. Install linuxptp:

   ```bash
   sudo apt install linuxptp
   ```

2. Make the configuration file `gptp-vlan73.cfg`. Put the name of your management interface in
   the last line:

   ```ini
   [global]
   gmCapable                  1
   masterOnly                 1

   priority1                  10
   priority2                  10
   domainNumber               0

   network_transport          L2
   delay_mechanism            P2P
   time_stamping              software
   twoStepFlag                1

   transportSpecific          0x8
   ptp_dst_mac                01:00:5E:00:00:0E
   p2p_dst_mac                01:00:5E:00:00:0E

   # The camera did not reply to Pdelay requests in our tests.
   asCapable                  true
   inhibit_delay_req          1

   logAnnounceInterval        0
   logSyncInterval            -3

   [eth0.73]
   ```

   These values agree with the PTP messages of the OEM control unit in our captures.

3. Start ptp4l:

   ```bash
   sudo ptp4l -f gptp-vlan73.cfg -m
   ```

   The output must show `assuming the grand master role`.

4. Start the driver with the `avtp` source:

   ```bash
   ros2 launch aether_cam_driver aether_cam.launch.py \
       management_interface:=eth0.73 video_interface:=eth0.86 \
       timestamp_source:=avtp
   ```

   Or set `timestamp_source: "avtp"` in `config/aether_cam_params.yaml`.

5. Check the timestamps:

   ```bash
   ros2 run aether_cam_driver check_timestamps.py /mac_94f2bbaabbcc/image_raw/compressed 100
   ```

   The script shows `delta = stamp − time of the host`. A negative value means that the stamp is
   older. With PTP, the mean delta is negative and stays the same when you start the camera
   again. Without PTP, it changes after each start of the camera.
