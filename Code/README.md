# OREVA Software

This directory contains the software components developed for the O.R.E.V.A rover, including LiDAR processing, hardware data acquisition, timestamp synchronization and offline camera video generation.

## Directory Structure

```text
Code/
├── hardware/
│   ├── camera/
│   │   └── camera_recorder.cpp
│   └── recording/
│       ├── lidar_camera_launcher
│       ├── start_synced_recording.sh
│       ├── clock_mapper.py
│       ├── lidar_duration_monitor.py
│       └── sync_dataset.py
├── tools/
│   └── compile_video.py
├── .gitignore
└── README.md
```

## 1. Hardware Platform

| Component | Configuration |
|---|---|
| Main computer | Raspberry Pi 5 |
| OS | Ubuntu 24.04 |
| ROS distribution | ROS 2 Jazzy |
| LiDAR | YDLIDAR X2 |
| LiDAR serial device | `/dev/ttyUSB0` |
| LiDAR topic | `/scan` |
| LiDAR frame | `laser_frame` |
| Camera | Waveshare IMX335 USB Camera (C) |
| Camera device | `/dev/video0` |
| Camera capture format | MJPG |
| Camera resolution | 2592 × 1944 |
| Configured camera frame rate | 30 FPS |

The LiDAR driver and ROS 2 environment are installed natively on the Raspberry Pi 5.

## 2. Camera Acquisition

### `hardware/camera/camera_recorder.cpp`

A custom C++ recorder using the Linux Video4Linux2 (V4L2) interface.

Responsibilities:

- Access the USB camera.
- Configure and acquire camera frames.
- Save frames as numbered JPEG images.
- Capture V4L2 buffer timestamps.
- Generate a CSV manifest for recorded frames.
- Preserve monotonic timestamps for synchronization.

The recorder uses camera buffer timestamps rather than filesystem modification times.

The configured camera mode is 2592 × 1944 MJPG at 30 FPS. Actual acquisition rate depends on the recording environment.

## 3. LiDAR and Camera Recording

### `hardware/recording/lidar_camera_launcher`

Coordinates the LiDAR and camera recording processes.

### `hardware/recording/start_synced_recording.sh`

Entry point for the synchronized recording workflow.

The recording pipeline is designed to:

1. Create a timestamped recording session.
2. Prepare separate storage for camera, LiDAR, timestamps and logs.
3. Start the required sensor acquisition processes.
4. Record LiDAR data using ROS 2 bag recording.
5. Record camera frames and their timestamps.
6. Monitor recording duration.
7. Shut down the processes in a controlled order.

### `hardware/recording/lidar_duration_monitor.py`

Monitors the LiDAR recording duration and supports recording-session validation.

## 4. Timestamp Mapping

### `hardware/recording/clock_mapper.py`

The camera recorder uses monotonic timestamps, while ROS messages and other system processes may use realtime timestamps.

The clock mapper samples the relationship between the monotonic and realtime clocks.

This allows timestamps from different clock domains to be related during offline processing.

The mapping is host-clock based. It does not represent a hardware-triggered synchronization mechanism.

## 5. LiDAR-Camera Synchronization

### `hardware/recording/sync_dataset.py`

Processes a completed recording session and generates synchronization indexes.

The synchronization workflow is LiDAR-first:

- Preserves every recorded LiDAR scan in the LiDAR index.
- Uses timestamp mapping to relate camera and LiDAR clock domains.
- Associates camera frames with LiDAR scans within a configurable tolerance.
- Generates CSV files for offline analysis.
- Produces a synchronization report.

### Synchronization outputs

| File | Purpose |
|---|---|
| `lidar_index.csv` | Index of recorded LiDAR scans |
| `camera_matches.csv` | Camera-to-LiDAR timestamp associations |
| `sync_report.txt` | Summary of synchronization results |
| `clock_mapping.csv` | Monotonic-to-realtime clock samples |
| `duration_result.json` | Recording duration information |

The default matching tolerance is 100 ms unless overridden by the synchronizer configuration.

A timestamp match indicates temporal proximity, not simultaneous hardware triggering or motion compensation.

## 6. Recording Dataset Structure

A recording session follows this general layout:

```text
recordings/
└── session_YYYYMMDD_HHMMSS/
    ├── camera/
    │   ├── frame_000001.jpg
    │   ├── frame_000002.jpg
    │   └── manifest.csv
    ├── lidar/
    │   └── lidar/
    │       ├── metadata.yaml
    │       └── lidar_0.mcap
    ├── timestamps/
    │   ├── clock_mapping.csv
    │   └── duration_result.json
    ├── logs/
    │   ├── camera.log
    │   ├── clock.log
    │   ├── lidar.log
    │   └── duration_monitor.log
    ├── lidar_index.csv
    ├── camera_matches.csv
    └── sync_report.txt
```

The exact contents depend on the recording and synchronization stages completed for that session.

Recording datasets are stored separately from the source repository.

## 7. Image Sequence to Video

### `tools/compile_video.py`

Utility for converting a recorded sequence of camera images into a video file.

This separates video encoding from live acquisition, avoiding the need to encode video while the camera is recording.

The resulting video is intended for offline visualization and analysis.

## 8. ROS 2 Visualization and Playback

LiDAR data is recorded in ROS 2 bag format and can be replayed for offline visualization.

The development laptop uses a Docker-based ROS 2 Jazzy environment for tools such as RViz2.

The Raspberry Pi 5 runs ROS 2 Jazzy natively.

This separation allows sensor acquisition to run on the rover while visualization and offline analysis are performed on the laptop.

## 9. Existing LiDAR Core

The previous hardware-independent YDLIDAR X2 packet decoder implementation has been replaced in this directory by the current hardware acquisition and recording code.

The ROS 2 driver used for live hardware acquisition is a separate ROS package installed on the Raspberry Pi 5.