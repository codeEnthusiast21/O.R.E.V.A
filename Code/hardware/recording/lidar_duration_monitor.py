#!/usr/bin/env python3

import argparse
import json
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from sensor_msgs.msg import LaserScan


class DurationMonitor(Node):
    def __init__(self, duration_seconds, output):
        super().__init__("oreva_lidar_duration_monitor")

        self.duration_ns = int(duration_seconds * 1_000_000_000)
        self.output = output
        self.first_stamp = None
        self.last_stamp = None
        self.scan_count = 0
        self.finished = False

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.on_scan,
            qos,
        )

        self.get_logger().info(
            f"Waiting for LiDAR scans; target span: {duration_seconds} seconds"
        )

    def on_scan(self, msg):
        if self.finished:
            return

        stamp = (
            int(msg.header.stamp.sec) * 1_000_000_000
            + int(msg.header.stamp.nanosec)
        )

        if stamp <= 0:
            return

        if self.first_stamp is None:
            self.first_stamp = stamp
            self.last_stamp = stamp
            self.scan_count = 1
            self.get_logger().info(f"First LiDAR timestamp: {stamp}")
            return

        if stamp <= self.last_stamp:
            return

        self.last_stamp = stamp
        self.scan_count += 1

        elapsed_ns = self.last_stamp - self.first_stamp

        if elapsed_ns >= self.duration_ns:
            result = {
                "status": "COMPLETED",
                "first_lidar_stamp_ns": self.first_stamp,
                "last_lidar_stamp_ns": self.last_stamp,
                "actual_duration_ns": elapsed_ns,
                "scan_count": self.scan_count,
                "completed_monotonic_ns": time.monotonic_ns(),
            }

            temporary = self.output + ".tmp"

            with open(temporary, "w") as file:
                json.dump(result, file, indent=2)
                file.flush()
                os.fsync(file.fileno())

            os.replace(temporary, self.output)

            self.finished = True
            self.get_logger().info(
                f"Target reached: {elapsed_ns / 1e9:.6f} seconds "
                f"across {self.scan_count} scans."
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("--duration must be positive")

    rclpy.init()
    node = DurationMonitor(args.duration, args.output)

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0 if node.finished else 1


if __name__ == "__main__":
    raise SystemExit(main())
