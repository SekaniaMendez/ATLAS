# ATLAS

**ATLAS** is a high-performance, cross-platform **LiDAR mapping and SLAM engine** designed to run **without ROS**, with a strong focus on **topographic-grade accuracy**, **low-level optimization**, and long-term **Computer Science / AI research value**.

ATLAS is developed as a **solo-developer research & engineering project**, but built with a clean, modular architecture suitable for collaboration, academic work, and future commercialization.

---

## Project Vision

ATLAS aims to own the full pipeline from **raw sensor data** to **georeferenced 3D deliverables** suitable for real-world use:

- Topography and surveying
- Civil engineering and infrastructure inspection
- Robotics and autonomous systems
- 3D reconstruction and visualization
- Research in SLAM, sensor fusion, and 3D perception

Unlike many existing solutions, ATLAS intentionally avoids heavy middleware dependencies and prioritizes:

- **Deterministic performance**
- **Explicit control over memory and data flow**
- **Cross-platform portability (macOS, Linux, Windows)**
- **Hardware-aware optimization**

---

## Core Objectives

### 1) LiDAR Driver Layer (ROS-independent)

- Direct integration with vendor SDKs (starting with **Livox Mid-360 / Livox-SDK2**)
- No ROS dependency
- Explicit control over:
  - network sockets
  - packet parsing
  - timestamp handling
- Support for:
  - point cloud packets
  - IMU packets
  - multi-LiDAR (future)

This layer is the **foundation** for everything else.

---

### 2) High-Performance LiDAR–Inertial SLAM

ATLAS targets a modern LiDAR–IMU pipeline inspired by state-of-the-art systems (e.g., FAST-LIO / FAST-LIO2 class of methods):

- tight LiDAR + IMU fusion
- incremental state estimation
- real-time operation
- deterministic memory usage

The SLAM core is written in **modern C++** and structured so internal components can be replaced and/or optimized independently.

---

### 3) Topographic-Grade Accuracy & GNSS Integration

A central goal of ATLAS is to operate at **surveying/topography precision levels**.

Planned features:

- Integration with **professional GNSS receivers** (e.g., CHCNAV i73)
- Support for:
  - RTK Fixed / Float
  - DGNSS
  - PPP (future)
- Proper coordinate frame handling:
  - local ENU
  - projected systems
  - global geodetic coordinates

This enables **georeferenced point clouds** directly usable in CAD/GIS workflows.

---

### 4) Ultra-Low-Level Optimization (Multi-Architecture)

ATLAS will explore performance optimization at multiple levels:

#### C++ level
- cache-friendly data structures
- explicit memory ownership
- minimal overhead abstractions

#### SIMD / vectorization
- compiler intrinsics where beneficial
- alignment-aware math routines

#### Assembly-level optimization
- architecture-specific code paths via conditional compilation
- target architectures:
  - **x86-64** (SSE/AVX/AVX2, optionally AVX-512 where available)
  - **ARM64** (NEON)

The intent is to push deterministic, real-time throughput by controlling the entire stack.

---

### 5) Artificial Intelligence & 3D Perception

ATLAS is not limited to geometric SLAM. A major long-term objective is integrating **AI-based 3D understanding**, including:

- semantic segmentation of point clouds
- object filtering (people, vehicles, furniture, vegetation)
- structural classification (walls, floors, terrain)
- change detection between scans

The AI pipeline is designed to:

- be optional (not required for core SLAM)
- run locally (offline-capable)
- be deployable on embedded systems

---

### 6) Visualization & Playback

ATLAS will provide multiple visualization paths:

- lightweight internal viewers (debug/development)
- export to standard formats (LAS/LAZ, PCD, etc.)
- optional **Unreal Engine** integration for:
  - high-fidelity visualization
  - path replay
  - simulation and analysis

---

## Repository Layout

```
ATLAS/
├── core/
│   ├── common/       # shared primitives and utilities
│   ├── imu/          # IMU models and processing
│   ├── gnss/         # GNSS interfaces, readers and positioning
│   ├── timesync/     # synchronization between sensor clocks
│   ├── slam/         # LiDAR-inertial state estimation and mapping
│   ├── sdk-coms/     # sensor/platform SDK adapters (Livox, ARKit)
│   └── ui-coms/      # communication with client UIs (iOS)
├── ai/            # optional 3D perception and local models
├── apps/          # probes, streaming demos and the native iOS viewer
├── config/        # runtime sensor configuration
├── third_party/   # vendor SDKs (as submodules)
├── tools/         # offline processing utilities
└── docs/          # technical documentation
```

---

## C++ configuration convention

Keep configuration structs and tunable defaults in a separate
`<name>_config.hpp` header (snake_case), next to the module's public headers.
Implementation-only configuration belongs in `src/<name>_config.hpp`.
Component headers include their configuration header to preserve existing usage.
New configuration fields and defaults must follow this convention.

- Preprocessing thresholds, including the minimum LiDAR distance in meters:
  [`sensor_preprocessor_config.hpp`](core/preprocessing/include/atlas/preprocessing/sensor_preprocessor_config.hpp).
- Internal IMU monitor defaults:
  [`imu_motion_monitor_config.hpp`](core/preprocessing/src/imu_motion_monitor_config.hpp).
- Livox source options:
  [`livox_source_config.hpp`](core/sdk-coms/livox/include/atlas/livox/livox_source_config.hpp).
- Viewer stream port, rate and limits:
  [`ui_stream_server_config.hpp`](core/ui-coms/atlas-stream/include/atlas/ui/ui_stream_server_config.hpp).
- Synchronization capacities and tolerances:
  [`synchronization_config.hpp`](core/timesync/include/atlas/timesync/synchronization_config.hpp).
- Voxel size, bounds and sample capacity:
  [`sparse_voxel_map_config.hpp`](core/slam/include/atlas/slam/sparse_voxel_map_config.hpp).
- Storage memory defaults:
  [`capture_config.hpp`](core/storage/include/atlas/storage/capture_config.hpp),
  [`paged_voxel_map_config.hpp`](core/storage/include/atlas/storage/paged_voxel_map_config.hpp),
  [`voxel_map_archive_config.hpp`](core/storage/include/atlas/storage/voxel_map_archive_config.hpp).
- Local SLAM, registration and app defaults:
  [`voxel_slam_config.hpp`](core/slam/include/atlas/slam/voxel_slam_config.hpp),
  [`voxel_registration_config.hpp`](core/slam/include/atlas/slam/voxel_registration_config.hpp),
  [`slam_app_config.hpp`](apps/common/slam_app_config.hpp).

Distances use meters (`_m`), squared distances use square meters, and time fields
state their units or use `std::chrono`. Derived values such as squared distance
remain implementation state; wire-format constants and physical conversion factors
remain with their protocols and algorithms. The Livox SDK network configuration
continues to use `config/livox/mid360.json`; iOS uses its native Swift/JSON configuration.
Changing a C++ default requires rebuilding the consuming application.

## Status

- [x] Cross-platform build system (CMake + Ninja)
- [x] Vendor SDK integration (Livox-SDK2)
- [x] Hardware communication probe (device discovery / IMU enable)
- [x] MID-360 point/IMU decoding and sensor data bus
- [x] Live Mac-to-iPhone point stream and Metal viewer
- [x] Local voxel-hash mapping prototype with gyro-assisted odometry and per-point
  motion compensation ([build, live use, replay and limits](docs/SLAM_PROTOTYPE.md))
- [ ] Full LiDAR–inertial estimator, loop closure and global relocalization
- [x] Temporal canvas confirmation and selective removal of visibility-inconsistent
  geometry, with preservation of occluded surfaces (experimental; no semantic motion recognition)
- [x] Sensor-independent sparse voxel canvas ([API and validation](docs/SPARSE_VOXEL_MAP.md))
- [x] Offline bounded-plane extraction, local reference frames and compact GLB geometry;
  automatic reconstruction after capture with coverage checks and a portable 3D viewer
  ([usage, validation and limits](docs/STRUCTURAL_GEOMETRY.md))
- [x] Live measured-plane meshes and reference axes in the iPhone viewer, with
  background extraction and replacement when the map changes
- [x] Geometric floor/wall/ceiling proposals, object candidates and human labeling
  of recorded captures; iPhone/iPad annotation workspace and versioned NPZ export
  ([start with `./startLabeling.sh --lan`](docs/SEMANTIC_LABELING.md))
- [ ] Persistent structural identities across scans, semantic room recognition and complete CAD/BIM reconstruction
- [x] Raw capture/replay, paged map storage and temporal synchronization ([usage and limits](docs/CAPTURE_AND_SYNCHRONIZATION.md))
- [x] Read-only Z1 GNSS reception over Wi-Fi, raw/CSV recording and checked RTK/GPS/UTC
  telemetry ([run `./startGnss.sh --seconds 60`](docs/GNSS_Z1.md)); map-anchor timing and mounting calibration remain pending
- [x] Joint LiDAR/GNSS/iPhone acquisition with owned-session shutdown and camera recovery
  ([run `./startFusion.sh`](docs/FUSION_SESSION.md))
- [x] Offline rigid GNSS georeferencing and a separate control-point layer in ATLAS Viewer,
  gated on measured mounting, clock and reference calibration ([usage and limits](docs/GEOREFERENCE.md))
- [ ] Online GNSS pose fusion and correction of internal map drift
- [ ] AI perception modules
- [x] Initial real-time visualization pipeline

---

## Research & Academic Relevance

ATLAS is suitable as a foundation for a Bachelor/Master thesis in **Computer Science / AI**, and for research topics such as:

- real-time SLAM
- sensor fusion
- high-performance computing
- embedded perception systems

The project prioritizes **clarity, documentation, and reproducibility** over quick demos.

---

## Philosophy

> **Own the entire stack.**

ATLAS is built on the idea that:

- understanding performance requires controlling all layers
- clean architecture outlives short-term frameworks
- research code should be readable, testable, and explainable

---

## License

ATLAS is licensed under the repository license.

Some submodules (e.g., vendor SDKs) are subject to their own licenses.

- [Fusión cámara–LiDAR como complemento de movimiento](docs/CAMERA_LIDAR_FUSION.md).
- [Rig ajustable de Blender: iPhone 14 Pro + MID-360 + bastón](hardware/rig/README.md).
- [Recorrido, referencias estructurales y controles de precisión](docs/PRECISION_WORKFLOW.md).
