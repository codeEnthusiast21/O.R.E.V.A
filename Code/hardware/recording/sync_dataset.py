#!/usr/bin/env python3

import argparse
import bisect
import csv
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan


def interpolate(value, x_values, y_values):
    """Interpolate y for x. Never extrapolate outside mapping coverage."""
    if not x_values or value < x_values[0] or value > x_values[-1]:
        return None

    pos = bisect.bisect_left(x_values, value)

    if pos < len(x_values) and x_values[pos] == value:
        return y_values[pos]

    if pos == 0 or pos == len(x_values):
        return None

    x0, x1 = x_values[pos - 1], x_values[pos]
    y0, y1 = y_values[pos - 1], y_values[pos]

    if x1 <= x0:
        return None

    return round(y0 + (value - x0) * (y1 - y0) / (x1 - x0))


def read_clock_mapping(path):
    rows = []

    with open(path, newline="") as file:
        for row in csv.DictReader(file):
            try:
                realtime = int(row["realtime_ns"])
                monotonic = int(row["monotonic_midpoint_ns"])
            except (KeyError, TypeError, ValueError):
                continue

            rows.append((realtime, monotonic))

    rows.sort()

    # Remove duplicate realtime values.
    unique = []
    for row in rows:
        if not unique or row[0] > unique[-1][0]:
            unique.append(row)

    if len(unique) < 2:
        raise RuntimeError("Clock mapping needs at least two valid samples.")

    return (
        [row[0] for row in unique],
        [row[1] for row in unique],
    )


def read_lidar_scans(bag_path):
    reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(bag_path),
            storage_id="mcap",
        ),
        rosbag2_py.ConverterOptions("", ""),
    )

    scans = []

    while reader.has_next():
        topic, serialized, bag_timestamp = reader.read_next()

        if topic != "/scan":
            continue

        msg = deserialize_message(serialized, LaserScan)

        realtime_ns = (
            int(msg.header.stamp.sec) * 1_000_000_000
            + int(msg.header.stamp.nanosec)
        )

        if realtime_ns <= 0:
            continue

        scans.append({
            "realtime_ns": realtime_ns,
            "bag_timestamp_ns": int(bag_timestamp),
        })

    scans.sort(key=lambda item: item["realtime_ns"])

    for index, scan in enumerate(scans, start=1):
        scan["index"] = index

    return scans


def read_camera_frames(camera_dir):
    manifest = camera_dir / "manifest.csv"

    if not manifest.exists():
        raise RuntimeError(f"Camera manifest not found: {manifest}")

    frames = []

    with open(manifest, newline="") as file:
        for row in csv.DictReader(file):
            try:
                timestamp = int(row["monotonic_timestamp_ns"])
                sequence = row.get("sequence", "")
                filename = row["filename"]
            except (KeyError, TypeError, ValueError):
                continue

            if timestamp <= 0 or not filename:
                continue

            image_path = camera_dir / filename

            frames.append({
                "sequence": sequence,
                "filename": filename,
                "monotonic_ns": timestamp,
                "image_exists": image_path.is_file(),
            })

    frames.sort(key=lambda item: item["monotonic_ns"])
    return frames


def match_frames(scans, frames, tolerance_ns):
    """Monotonic, one-to-one nearest matching."""
    camera_position = 0
    matches = {}
    used_cameras = set()

    for scan in scans:
        lidar_time = scan["monotonic_ns"]

        if lidar_time is None:
            continue

        # Discard camera frames that are too early to match this scan.
        while camera_position < len(frames):
            camera_time = frames[camera_position]["monotonic_ns"]
            if camera_time < lidar_time - tolerance_ns:
                camera_position += 1
            else:
                break

        if camera_position >= len(frames):
            continue

        # Choose the closer of the current and next camera frame.
        best_position = camera_position

        if camera_position + 1 < len(frames):
            current_delta = abs(
                frames[camera_position]["monotonic_ns"] - lidar_time
            )
            next_delta = abs(
                frames[camera_position + 1]["monotonic_ns"] - lidar_time
            )

            if next_delta < current_delta:
                best_position = camera_position + 1

        camera = frames[best_position]
        delta = camera["monotonic_ns"] - lidar_time

        if abs(delta) <= tolerance_ns:
            matches[scan["index"]] = {
                "camera_position": best_position,
                "delta_ns": delta,
            }
            used_cameras.add(best_position)
            camera_position = best_position + 1

    return matches, used_cameras


def main():
    parser = argparse.ArgumentParser(
        description="Synchronize LiDAR scans and camera frames."
    )
    parser.add_argument("--session", required=True)
    parser.add_argument("--tolerance-ms", type=float, default=100.0)
    args = parser.parse_args()

    if args.tolerance_ms < 0:
        parser.error("--tolerance-ms cannot be negative")

    session = Path(args.session).expanduser().resolve()
    bag_path = session / "lidar" / "lidar"
    camera_dir = session / "camera"
    clock_path = session / "timestamps" / "clock_mapping.csv"

    for path in (bag_path, camera_dir, clock_path):
        if not path.exists():
            raise RuntimeError(f"Required path not found: {path}")

    realtime_values, monotonic_values = read_clock_mapping(clock_path)
    scans = read_lidar_scans(bag_path)
    frames = read_camera_frames(camera_dir)

    if not scans:
        raise RuntimeError("No valid LiDAR scans found in the bag.")

    # Convert LiDAR REALTIME header stamps into the camera MONOTONIC domain.
    outside_mapping = 0

    for scan in scans:
        mapped = interpolate(
            scan["realtime_ns"],
            realtime_values,
            monotonic_values,
        )
        scan["monotonic_ns"] = mapped

        if mapped is None:
            outside_mapping += 1

    tolerance_ns = int(args.tolerance_ms * 1_000_000)

    matches, used_cameras = match_frames(
        scans,
        frames,
        tolerance_ns,
    )

    lidar_index_path = session / "lidar_index.csv"
    camera_matches_path = session / "camera_matches.csv"
    report_path = session / "sync_report.txt"

    # Every valid LiDAR scan gets a row, matched or unmatched.
    with open(lidar_index_path, "w", newline="") as file:
        fields = [
            "lidar_index",
            "header_realtime_ns",
            "header_monotonic_ns",
            "bag_timestamp_ns",
            "match_status",
            "camera_sequence",
            "camera_filename",
            "camera_delta_ns",
            "camera_image_exists",
        ]

        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()

        for scan in scans:
            match = matches.get(scan["index"])
            camera = (
                frames[match["camera_position"]]
                if match else None
            )

            writer.writerow({
                "lidar_index": scan["index"],
                "header_realtime_ns": scan["realtime_ns"],
                "header_monotonic_ns": (
                    scan["monotonic_ns"]
                    if scan["monotonic_ns"] is not None else ""
                ),
                "bag_timestamp_ns": scan["bag_timestamp_ns"],
                "match_status": "MATCHED" if match else "UNMATCHED",
                "camera_sequence": camera["sequence"] if camera else "",
                "camera_filename": camera["filename"] if camera else "",
                "camera_delta_ns": match["delta_ns"] if match else "",
                "camera_image_exists": (
                    camera["image_exists"] if camera else ""
                ),
            })

    # Every valid camera manifest row gets a row too.
    with open(camera_matches_path, "w", newline="") as file:
        fields = [
            "camera_sequence",
            "filename",
            "monotonic_timestamp_ns",
            "match_status",
            "lidar_index",
            "delta_ns",
            "image_exists",
        ]

        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()

        reverse_matches = {
            match["camera_position"]: (lidar_index, match["delta_ns"])
            for lidar_index, match in matches.items()
        }

        for position, camera in enumerate(frames):
            linked = reverse_matches.get(position)

            writer.writerow({
                "camera_sequence": camera["sequence"],
                "filename": camera["filename"],
                "monotonic_timestamp_ns": camera["monotonic_ns"],
                "match_status": "MATCHED" if linked else "UNMATCHED",
                "lidar_index": linked[0] if linked else "",
                "delta_ns": linked[1] if linked else "",
                "image_exists": camera["image_exists"],
            })

    matched = len(matches)
    unmatched_lidar = len(scans) - matched
    unmatched_camera = len(frames) - len(used_cameras)
    missing_images = sum(not frame["image_exists"] for frame in frames)
    missing_matched_images = sum(
        not frames[item["camera_position"]]["image_exists"]
        for item in matches.values()
    )

    lidar_mapped = len(scans) - outside_mapping

    report = [
        "OREVA SYNCHRONIZATION REPORT",
        "============================",
        f"Session: {session}",
        f"Matching tolerance: {args.tolerance_ms:.3f} ms",
        "",
        f"Valid LiDAR scans: {len(scans)}",
        f"LiDAR scans mapped to monotonic time: {lidar_mapped}",
        f"LiDAR scans outside clock mapping: {outside_mapping}",
        f"Valid camera manifest frames: {len(frames)}",
        f"Matched LiDAR-camera pairs: {matched}",
        f"Unmatched LiDAR scans: {unmatched_lidar}",
        f"Unmatched camera frames: {unmatched_camera}",
        f"Missing camera JPEG files: {missing_images}",
        f"Matched frames with missing JPEG files: {missing_matched_images}",
        "",
        f"LiDAR index: {lidar_index_path}",
        f"Camera matches: {camera_matches_path}",
    ]

    report_path.write_text("\n".join(report) + "\n")

    print("\n".join(report))


if __name__ == "__main__":
    main()
