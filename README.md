# O.R.E.V.A

O.R.E.V.A is a rover development project focused on building a mobile robotic platform with integrated sensing, data acquisition, perception and autonomous navigation capabilities.

The project combines mechanical design, electronics, embedded systems and robotics software.

## System Overview

The current software setup uses:

- **Compute:** Raspberry Pi 5
- **Operating System:** Ubuntu 24.04
- **Robotics Middleware:** ROS 2 Jazzy
- **LiDAR:** YDLIDAR X2
- **Camera:** Waveshare IMX335 USB Camera (C)
- **Visualization and Offline Playback:** RViz2
- **Development Environment:** Ubuntu laptop with ROS 2 Jazzy in Docker

## Repository Structure

```text
O.R.E.V.A/
├── Code/
│   ├── hardware/
│   │   ├── camera/
│   │   └── recording/
│   ├── tools/
│   └── README.md
├── Electrical/
├── Mechanical/
├── Simulation/
├── OREVA-Sys-Arch.png
└── README.md
```

## Current Software Capabilities

### 1. LiDAR Integration

- YDLIDAR X2 connected to the Raspberry Pi 5.
- ROS 2 driver integration.
- Live LaserScan publication on `/scan`.
- LiDAR data recording using ROS 2 bag files.
- Static transform between `base_link` and `laser_frame`.

### 2. Camera Integration

- Waveshare IMX335 USB camera connected through V4L2.
- Custom C++ camera recorder.
- Configured capture mode: 2592 × 1944 MJPG at 30 FPS.
- Numbered JPEG frame storage.
- Timestamp manifest generated alongside recorded frames.

### 3. Synchronized Data Acquisition

A recording pipeline has been developed to acquire LiDAR and camera data in the same recording session.

It includes:

- Coordinated startup of the LiDAR and camera recording processes.
- ROS 2 bag recording for LiDAR.
- Camera frame recording with V4L2 buffer timestamps.
- Monotonic-to-realtime clock mapping.
- Recording duration monitoring.
- LiDAR-first synchronization.
- CSV indexes and camera-to-LiDAR matching reports.
- Logging and process shutdown handling.

The synchronization workflow preserves the LiDAR scan sequence and associates camera frames using timestamp tolerance. It does not claim hardware-triggered synchronization.

### 4. Offline Video Generation

A Python utility is included to convert recorded camera image sequences into video files.

This allows image acquisition to remain independent of video encoding during rover data collection.

## Software Documentation

See [`Code/README.md`](Code/README.md) for:

- Software modules and source files.
- Hardware setup.
- Recording pipeline.
- Timestamp and synchronization design.
- Dataset structure.
- Video generation.
- Execution and development instructions.

## Development Status

| Component | Status |
|---|---|
| Mechanical chassis design | Under development |
| Electrical system | Under development |
| YDLIDAR X2 ROS 2 integration | Implemented and tested |
| Camera acquisition | Implemented and tested |
| LiDAR bag recording | Implemented and tested |
| Camera frame recording | Implemented and tested |
| Timestamp mapping | Implemented |
| LiDAR-camera synchronization | Implemented |
| Offline video encoder | Source included |
| IMU integration | Planned |
| Wheel encoder integration | Planned |
| Fused odometry | Planned |
| SLAM and mapping | Planned |
| Autonomous navigation | Planned |

## Repository Guidelines

The repository stores source code, configuration, documentation and engineering design files.

Large generated datasets, camera recordings, ROS bag files, temporary logs and build artifacts are not intended to be committed.
# Syetem Architecture Block Diagram
![alt text](OREVA-Sys-Arch.png)