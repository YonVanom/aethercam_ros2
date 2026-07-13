# PTP and AVTP Timestamps

This document describes how the `timestamp_source` parameter works, why PTP is required for the AVTP timestamp source, and how to set it up.

## Overview

The `timestamp_source` parameter controls how `header.stamp` is set on published
`sensor_msgs/msg/CompressedImage` messages:

- **`"system"`** (default): Uses `this->now()` — the timestamp reflects the time the frame
  completed reassembly and was published. This is always accurate regardless of whether PTP is
  running.

- **`"avtp"`**: Uses the camera's AVTP frame-start timestamp (offset 12-15, 32-bit BE,
  nanoseconds-within-second) combined with ROS2 clock seconds, with boundary correction.
  This timestamps the frame based on when the camera **captured** it, not when it was received.
  When PTP is running, the camera's clock is synchronized with your host, so the timestamp is
  **approximately 66ms behind real-time** (2 full frame intervals of latency).

> **IMPORTANT:** The AVTP timestamp should only be used when PTP is **enabled and synchronized**.
> Without PTP, the camera's internal clock drifts independently, leading to wildly inconsistent
> timestamps (see "Why PTP is required" below).

## Why PTP is required for AVTP timestamps

The AVTP timestamp field contains the **camera's hardware capture time** (nanoseconds-within-second
on frame-start packets, 0 on continuations). This timer is **not synchronized** with your host
unless PTP is running.

### Without PTP (clock drift)

When `timestamp_source: "avtp"` is used **without** PTP, the camera's clock will be offset from the host clock:

```
delta (ms) = wall_clock - stamp
```

Example runs with `check_timestamps.py` (100 samples each):

```
# Run 1 — camera clock behind
Stats over 100 samples:
  delta (ms):  min=-325.6  max=-263.9  mean=-294.1  stddev=18.6
  frame interval (ms): min=33.3  max=33.4  mean=33.4  stddev=0.0
  effective fps: 29.97

# Run 2 — camera clock ahead
Stats over 100 samples:
  delta (ms):  min=229.3  max=290.1  mean=260.4  stddev=18.4
  frame interval (ms): min=33.3  max=33.4  mean=33.4  stddev=0.0
  effective fps: 29.97
```

The mean delta differs greatly between runs (-294ms → +260ms), and the timestamp is effectively
unreliable for absolute timing.

### With PTP (synchronized)

When PTP is running, the camera's clock is synchronized with your host. The timestamp reflects
the capture time with only transit + processing delay:

```
Stats over 100 samples:
  delta (ms):  min=-100.2  max=-37.1  mean=-66.2  stddev=18.6
  frame interval (ms): min=33.3  max=33.4  mean=33.4  stddev=0.0
  effective fps: 29.97
```

The mean delta is consistently **-66ms** (≈ 2 frame intervals of latency).

This 66ms delay is likely the camera's internal pipeline latency, not PTP-related. PTP only ensures
the **camera's clock** is synchronized with your host — the additional latency remains.

## How to use PTP

For the AVTP timestamp to be reliable, you need PTP running on the management VLAN:

1. **Install linuxptp** (if not already installed):
   ```bash
   sudo apt install linuxptp
   ```

2. **Start the PTP grandmaster clock** on your management VLAN subinterface (e.g., `eth0.73`):

   ```bash
   sudo phc2sys -s eth0.73 -c CLOCK_REALTIME -S -l 4
   ```

3. **Verify PTP is running**:
   ```bash
   ptp4l -i eth0.73 -m
   ```

   You should see "Selected clock" and "Grandmaster" status in the output.

4. **Configure the node** with the AVTP timestamp source:

   ```bash
   ros2 launch aether_cam_driver aether_cam.launch.py \
       management_interface:=eth0.73 video_interface:=eth0.86 \
       timestamp_source:=avtp
   ```

   **OR** edit `config/aether_cam_params.yaml` and set:
   ```yaml
   /aether_cam_node:
     ros__parameters:
       timestamp_source: "avtp"
   ```

5. **Verify timestamps are stable** using `check_timestamps.py`:
   ```bash
   ros2 run aether_cam_driver check_timestamps.py /mac_5cf8006e48aa/image_raw/compressed 100
   ```

   You should see a mean delta around **-60 to -70ms** with low variance.

## PTP Configuration

### Example gptp-vlan73.cfg

Example configuration for a grandmaster PTP instance on VLAN 73:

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

# The device does not answer our Pdelay requests.
asCapable                   true
inhibit_delay_req           1

logAnnounceInterval        0
logSyncInterval            -3

[enp5s0.73]
```

Adjust the interface name (e.g., `eth0.73`, `enp5s0.73`) to match your setup.

Start the PTP instance:
```bash
sudo gptp -i enp5s0.73
```

### Alternative: Using ptp4l/phc2sys

If you prefer to use the command-line tools directly:

```bash
# Start PTP grandmaster
sudo ptp4l -i eth0.73 -m -g

# In another terminal, sync to it
sudo phc2sys -s eth0.73 -c CLOCK_REALTIME -S -l 4
```
