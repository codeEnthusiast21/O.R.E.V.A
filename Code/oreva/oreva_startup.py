#!/usr/bin/env python3

import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

HOME = Path.home()
STATUS = HOME / "oreva_data/system_status.json"
LOG = HOME / "oreva_data/logs/startup_lidar.log"

CAMERA_ID = "0abd:8050"
CAMERA_SERIAL = "20250606105"
LIDAR_ID = "10c4:ea60"


def save_status(system, lidar, camera, details):
    data = {
        "system": system,
        "lidar": lidar,
        "camera": camera,
        "timestamp": datetime.now(timezone.utc).isoformat(),
        "details": details
    }

    STATUS.parent.mkdir(parents=True, exist_ok=True)
    temp = STATUS.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2) + "\n")
    os.replace(temp, STATUS)
    print(json.dumps(data, indent=2), flush=True)


def usb_present(device_id):
    result = subprocess.run(
        ["lsusb", "-d", device_id],
        capture_output=True, text=True
    )
    return result.returncode == 0 and bool(result.stdout.strip())


def check_camera():
    if not usb_present(CAMERA_ID):
        return False, "Camera USB ID not detected"

    if not Path("/dev/video0").exists():
        return False, "/dev/video0 unavailable"

    result = subprocess.run(
        ["v4l2-ctl", "-d", "/dev/video0", "--all"],
        capture_output=True, text=True, timeout=8
    )

    match = re.search(
        r"^\s*Serial\s*:\s*(\S+)",
        result.stdout, re.MULTILINE
    )

    if result.returncode != 0 or not match:
        return False, "Camera V4L2 query failed"

    if match.group(1) != CAMERA_SERIAL:
        return False, "Camera serial mismatch"

    return True, "USB ID and camera serial verified"


class ScanCheck(Node):
    def __init__(self):
        super().__init__("oreva_startup_scan_check")
        self.received = False

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.subscription = self.create_subscription(
            LaserScan, "/scan", self.callback, qos
        )

    def callback(self, msg):
        self.received = True


def main():
    save_status("STARTING", "NOT_CHECKED", "NOT_CHECKED", {})

    LOG.parent.mkdir(parents=True, exist_ok=True)

    camera_ok, camera_detail = check_camera()
    print("Camera:", camera_detail, flush=True)

    if not usb_present(LIDAR_ID):
        save_status(
            "FAILED", "FAILED",
            "OK" if camera_ok else "FAILED",
            {"lidar": "CP210x USB bridge not detected",
             "camera": camera_detail}
        )
        return 1

    log_file = open(LOG, "a", buffering=1)

    driver = subprocess.Popen(
        ["ros2", "launch", "ydlidar_ros2_driver",
         "ydlidar_launch.py"],
        stdout=log_file,
        stderr=subprocess.STDOUT
    )

    node = None
    lidar_ok = False

    try:
        rclpy.init()
        node = ScanCheck()

        deadline = time.monotonic() + 30

        while time.monotonic() < deadline:
            if driver.poll() is not None:
                break

            if node.received:
                lidar_ok = True
                break

            rclpy.spin_once(node, timeout_sec=0.2)

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    if not lidar_ok:
        if driver.poll() is None:
            driver.terminate()
            try:
                driver.wait(timeout=8)
            except subprocess.TimeoutExpired:
                driver.kill()
                driver.wait()

        log_file.close()

        save_status(
            "FAILED", "FAILED",
            "OK" if camera_ok else "FAILED",
            {"lidar": "No /scan messages received within 30 seconds",
             "camera": camera_detail}
        )
        return 1

    system = "READY" if camera_ok else "DEGRADED"

    save_status(
        system, "OK",
        "OK" if camera_ok else "FAILED",
        {"lidar": "USB detected and /scan messages received",
         "camera": camera_detail}
    )

    print("Startup checks complete. LiDAR driver remains running.",
          flush=True)

    result = driver.wait()
    log_file.close()
    return result


if __name__ == "__main__":
    sys.exit(main())
