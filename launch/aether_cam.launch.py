#!/usr/bin/env python3
"""Launch file for the aether_cam_driver node.

Loads default parameters from config/aether_cam_params.yaml (see that file, and the plan's
"Key ROS2 parameters" section, for what each one means) and lets the most commonly-tweaked
scalar parameters be overridden individually from the command line, e.g.:

    ros2 launch aether_cam_driver aether_cam.launch.py management_interface:=eth0.100

    ros2 launch aether_cam_driver aether_cam.launch.py \
        pcap_replay_file:=/path/to/video.pcap dump_dir:=/tmp/aether_dump \
        exit_on_replay_eof:=true

Any launch argument left at its default resolves (via yaml.safe_load, per launch_ros'
parameter-evaluation rules) to exactly the same value baked into config/aether_cam_params.yaml,
so running this launch file with no arguments at all is equivalent to loading that file directly
via `ros2 run aether_cam_driver aether_cam_driver_node --ros-args --params-file ...`.

`camera_macs`/`camera_names` (the static per-camera MAC -> name map) are intentionally NOT
exposed as launch arguments -- they are parallel lists and awkward to pass as CLI args. Edit
config/aether_cam_params.yaml directly, or point `params_file` at your own yaml, to configure
them. See README.md for the multi-camera naming scheme.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'aether_cam_driver'
NODE_NAME = 'aether_cam_node'


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory(PACKAGE_NAME), 'config', 'aether_cam_params.yaml'
    )

    declared_arguments = [
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to the ROS2 parameters YAML file to load as the base config.',
        ),
        DeclareLaunchArgument(
            'management_interface',
            default_value='',
            description=(
                'VLAN subinterface for the IP-level control channel (DHCP-lite/status listener/'
                'prober), e.g. "eth0.73". Must already exist -- this node never creates '
                'interfaces or assigns IPs (see README prerequisite). Required for live mode; '
                'ignored when pcap_replay_file is set.'
            ),
        ),
        DeclareLaunchArgument(
            'video_interface',
            default_value='',
            description=(
                'Where the raw AVTP video capture actually binds; empty (default) means "same '
                'as management_interface". Set this to a dedicated VLAN subinterface (e.g. '
                '"eth0.86", no IP needed) if your camera\'s video stream rides a different VLAN '
                'than its control channel -- see README for why a real subinterface is '
                'recommended over just pointing this at the physical interface.'
            ),
        ),
        DeclareLaunchArgument(
            'pcap_replay_file',
            default_value='',
            description=(
                'Path to a .pcap/.pcapng file to replay instead of live capture. Non-empty '
                'selects offline replay mode and disables the DHCP-lite responder and '
                'stream-start prober entirely (no privileges needed in this mode).'
            ),
        ),
        DeclareLaunchArgument(
            'ethertype',
            default_value='0x88B5',
            description='EtherType to filter on (pre-standard AVTP-like frames).',
        ),
        DeclareLaunchArgument(
            'bpf_filter_override',
            default_value='',
            description=(
                'Override the auto-generated BPF filter, e.g. "vlan and ether proto 0x88b5" '
                'if ever run against a physical trunk interface instead of a VLAN subinterface.'
            ),
        ),
        DeclareLaunchArgument(
            'promiscuous',
            default_value='false',
            description=(
                'Enable promiscuous mode on the capture socket. Only needed as an alternative '
                'to giving video_interface its own VLAN subinterface (the recommended setup, '
                'see README) -- many NICs (e.g. Intel igb/e1000e) otherwise drop frames in '
                'hardware for VLANs with no registered subinterface. If libpcap cannot set '
                'promiscuous mode with cap_net_raw (what apply_setcap.sh grants), also grant '
                'cap_net_admin (see README).'
            ),
        ),
        DeclareLaunchArgument('dhcp_listen_port', default_value='10067'),
        DeclareLaunchArgument('dhcp_client_port', default_value='10068'),
        DeclareLaunchArgument('ip_base', default_value='160.48.199.0'),
        DeclareLaunchArgument('ip_range_start', default_value='10'),
        DeclareLaunchArgument('ip_range_end', default_value='126'),
        DeclareLaunchArgument('probe_port', default_value='30456'),
        DeclareLaunchArgument(
            'probe_timeout_ms',
            default_value='3000',
            description=(
                'Per-attempt budget for a single stream-start probe send-then-wait. A probe is '
                'only ever sent in reaction to the camera pinging this host on probe_port (see '
                'the camera status listener), and gets retried on the camera\'s own ping cadence '
                '-- so a single attempt is enough; tune if your camera\'s reply latency differs.'
            ),
        ),
        DeclareLaunchArgument(
            'stream_liveness_timeout_ms',
            default_value='5000',
            description=(
                'How long a registered camera can go without a single AVTP packet before it is '
                'treated as no longer streaming and becomes eligible for a fresh stream-start '
                'probe (e.g. after reconnecting following a dropped link). Real streaming sends '
                'packets every ~33ms (30fps), so this is set far above normal jitter.'
            ),
        ),
        DeclareLaunchArgument(
            'ack_status_pings',
            default_value='true',
            description=(
                'ACK each status ping (every 2s) like the OEM host does. Without an ACK within '
                '1000ms the camera raises error 14 (PROTO_TIMEOUT).'
            ),
        ),
        DeclareLaunchArgument('max_cameras', default_value='8'),
        DeclareLaunchArgument('watchdog_max_packets_per_frame', default_value='400'),
        DeclareLaunchArgument('watchdog_timeout_ms', default_value='500'),
        DeclareLaunchArgument(
            'dump_dir',
            default_value='',
            description=(
                'If non-empty, write each completed frame as dump_dir/frame_%05d.jpg -- handy '
                'for offline verification and live debugging.'
            ),
        ),
        DeclareLaunchArgument(
            'exit_on_replay_eof',
            default_value='false',
            description='Replay mode only: exit once the replay file is exhausted (test-harness convenience).',
        ),
        DeclareLaunchArgument(
            'timestamp_source',
            default_value='system',
            description=(
                'How to stamp header.stamp on published CompressedImage messages. '
                '"system" (default): use this->now() (reassembly-complete time). '
                '"avtp": hybrid mode — ROS2 clock seconds combined with the AVTP '
                'frame-start timestamp\'s nanoseconds-within-second (camera-side '
                'capture precision), with boundary correction for frames captured '
                'near a second boundary. Use "avtp" only when the camera is '
                'PTP-synchronised to the host clock: without PTP the camera clock has '
                'an arbitrary offset, so the stamps are meaningless.'
            ),
        ),
        DeclareLaunchArgument(
            'publish_raw',
            default_value='false',
            description=(
                'If true, decode each completed JPEG with libjpeg-turbo and publish '
                'sensor_msgs/msg/Image (encoding "rgb8") on <camera_id>/image_raw in '
                'addition to the CompressedImage topic. The decode is skipped when the '
                'raw topic has no subscribers, so enabling this costs nothing unless '
                'someone is actually listening.'
            ),
        ),
    ]

    aether_cam_node = Node(
        package=PACKAGE_NAME,
        executable='aether_cam_driver_node',
        name=NODE_NAME,
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'management_interface': LaunchConfiguration('management_interface'),
                'video_interface': LaunchConfiguration('video_interface'),
                'pcap_replay_file': LaunchConfiguration('pcap_replay_file'),
                'ethertype': LaunchConfiguration('ethertype'),
                'bpf_filter_override': LaunchConfiguration('bpf_filter_override'),
                'promiscuous': LaunchConfiguration('promiscuous'),
                'dhcp_listen_port': LaunchConfiguration('dhcp_listen_port'),
                'dhcp_client_port': LaunchConfiguration('dhcp_client_port'),
                'ip_base': LaunchConfiguration('ip_base'),
                'ip_range_start': LaunchConfiguration('ip_range_start'),
                'ip_range_end': LaunchConfiguration('ip_range_end'),
                'probe_port': LaunchConfiguration('probe_port'),
                'probe_timeout_ms': LaunchConfiguration('probe_timeout_ms'),
                'stream_liveness_timeout_ms': LaunchConfiguration('stream_liveness_timeout_ms'),
                'ack_status_pings': LaunchConfiguration('ack_status_pings'),
                'max_cameras': LaunchConfiguration('max_cameras'),
                'watchdog_max_packets_per_frame': LaunchConfiguration('watchdog_max_packets_per_frame'),
                'watchdog_timeout_ms': LaunchConfiguration('watchdog_timeout_ms'),
                'dump_dir': LaunchConfiguration('dump_dir'),
                'exit_on_replay_eof': LaunchConfiguration('exit_on_replay_eof'),
                'timestamp_source': LaunchConfiguration('timestamp_source'),
                'publish_raw': LaunchConfiguration('publish_raw'),
            },
        ],
    )

    return LaunchDescription(declared_arguments + [aether_cam_node])
