#!/usr/bin/env python3
"""Subscribe to CompressedImage topics and print stamp vs wall-clock delta.

Usage:
    ros2 run aether_cam_driver check_timestamps.py [topic] [max_samples]

    # Default topic (/image_raw/compressed), run forever:
    ros2 run aether_cam_driver check_timestamps.py

    # Specific camera topic, 1000 samples then stats:
    ros2 run aether_cam_driver check_timestamps.py /mac_94f2bbaabbcc 1000

    # Full topic path, 100 samples:
    ros2 run aether_cam_driver check_timestamps.py /mac_94f2bbaabbcc/image_raw/compressed 100

After max_samples (if given), prints min/max/mean/stddev of the delta and exits.
"""

import sys
import statistics
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class StampChecker(Node):
    def __init__(self, topic: str, max_samples: int = 0):
        super().__init__('stamp_checker')
        if not topic.endswith('/image_raw/compressed'):
            topic = topic.rstrip('/') + '/image_raw/compressed'
        self.create_subscription(CompressedImage, topic, self.cb, 10)
        self._max = max_samples
        self._count = 0
        self._deltas = []
        self._stamps_ns = []
        print(f"Listening on {topic}  "
              f"({'max ' + str(max_samples) + ' samples' if max_samples else 'forever'}, Ctrl-C to stop)\n")

    def cb(self, msg):
        stamp = msg.header.stamp
        now = self.get_clock().now()
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        now_ns = now.nanoseconds
        delta_ms = (stamp_ns - now_ns) / 1e6
        self._count += 1
        self._deltas.append(delta_ms)
        self._stamps_ns.append(stamp_ns)
        print(f"  #{self._count:<5d}  stamp={stamp.sec}.{stamp.nanosec:09d}  "
              f"delta={delta_ms:+.1f}ms  frame_id={msg.header.frame_id}")

        if self._max and self._count >= self._max:
            self._print_stats()
            raise SystemExit(0)

    def _print_stats(self):
        d = self._deltas
        print(f"\n{'=' * 60}")
        print(f"Stats over {len(d)} samples:")
        print(f"  delta (ms):  min={min(d):.1f}  max={max(d):.1f}  "
              f"mean={statistics.mean(d):.1f}  stddev={statistics.stdev(d):.1f}")
        # Inter-frame interval (from stamps, not wall clock)
        if len(self._stamps_ns) >= 2:
            intervals = [self._stamps_ns[i + 1] - self._stamps_ns[i]
                         for i in range(len(self._stamps_ns) - 1)]
            intervals_ms = [x / 1e6 for x in intervals]
            print(f"  frame interval (ms): min={min(intervals_ms):.1f}  "
                  f"max={max(intervals_ms):.1f}  mean={statistics.mean(intervals_ms):.1f}  "
                  f"stddev={statistics.stdev(intervals_ms):.1f}")
            fps = 1e9 / statistics.mean(intervals) if statistics.mean(intervals) > 0 else 0
            print(f"  effective fps: {fps:.2f}")
        print(f"{'=' * 60}")


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/image_raw/compressed'
    max_samples = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    rclpy.init()
    rclpy.spin(StampChecker(topic, max_samples))


if __name__ == '__main__':
    main()
