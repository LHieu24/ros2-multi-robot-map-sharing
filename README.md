# ROS 2 Multi-Robot Map Sharing

[Tiếng Việt](README_VI.md) · [Deployment guide (VI)](docs/RUNBOOK_VI.md)

**Graduation project — Lê Vũ Đức Hiếu (LHieu24)**  
University of Engineering and Technology, Vietnam National University, Hanoi (VNU-UET)  
Supervisor: Dr. Phạm Duy Hưng

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Python](https://img.shields.io/badge/Python-Numerical%20processing-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-Nav2%20plugin-00599C?logo=cplusplus)
![TurtleBot 4](https://img.shields.io/badge/Hardware-TurtleBot%204-0D9488)

## Overview

A cooperative navigation system that lets multiple mobile robots exchange obstacle and free-space observations while retaining independent occupancy-grid maps, localization, and navigation. Instead of merging all base maps into one, the system estimates rigid 2D map relationships from overlapping LiDAR observations and uses those relationships to exchange spatial information.

Implemented with ROS 2 Jazzy, Python, C++, AMCL and Nav2; evaluated using three physical TurtleBot 4 robots.

![Shared obstacle received by robot 2 in RViz](assets/rviz-shared-obstacle.png)

*R01 experiment: the shared obstacle is displayed in robot 2's own map frame.*

## Key features

- Independent robot maps and AMCL localization, with namespace-specific ROS nodes.
- LiDAR scan registration using nearest-neighbor distances, Powell optimization and acceptance checks.
- SE(2) relation graph supporting direct transforms, inverse transforms and composition through intermediate robots.
- Projection of occupied and observed-free regions onto a reference grid, with updates based on observation source and time.
- Cross-source obstacle clearing: a robot can clear cells introduced by another robot using sufficient new FREE evidence.
- A custom C++ Nav2 global-costmap layer consuming full obstacle snapshots in each receiver's map frame.
- Configurable robot membership, unit tests and integration-test scripts.

## System architecture

```mermaid
flowchart TD
    A["Robot 1: LiDAR + AMCL + Map 1"] --> REG["LiDAR registration + pose transforms"]
    B["Robot 2: LiDAR + AMCL + Map 2"] --> REG
    C["Robot 3: LiDAR + AMCL + Map 3"] --> REG
    REG --> GRAPH["SE(2) map relation registry / graph"]
    A --> OBS["Per-robot OCCUPIED / FREE observations"]
    B --> OBS
    C --> OBS
    OBS --> BR["Shared map bridge"]
    GRAPH --> BR
    BR --> MGR["Shared obstacle manager: reference-grid evidence"]
    MGR --> OUT["Per-robot snapshots via bridge"]
    GRAPH --> OUT
    OUT --> N1["Robot 1 Nav2 global costmap"]
    OUT --> N2["Robot 2 Nav2 global costmap"]
    OUT --> N3["Robot 3 Nav2 global costmap"]
```

For homogeneous map coordinates, a map-to-map transform is a planar rotation and translation. With the convention T(target ← source), an indirect relation can be composed as T(3 ← 1) = T(3 ← 2) · T(2 ← 1). The registry stores validated relations so robots can share observations across a connected graph without forcing the base maps into a single coordinate frame.

## Experimental results

The following are recorded outcomes from the 30 November 2026 evaluation; they are not newly reproduced benchmarks.

| Evaluation | Recorded outcome |
| --- | --- |
| Hardware and direct map relations | 3 TurtleBot 4 robots, 3 accepted direct edges |
| Map-to-map landmark check (3 landmarks, map1 → map2) | Mean discrepancy 0.356 m; RMSE 0.375 m |
| R01: cross-source clearing | 13 cells introduced by robot 1 cleared after sufficient robot 2 FREE evidence |
| C01: robot 2 global costmap ROI | Cost changed 0 → 100 → 0 |
| D01: navigation with sharing enabled | SUCCEEDED; 39.361 s to recorded terminal status; 6.523 m from odometry |

The landmark RMSE is a map-coordinate discrepancy, not the LiDAR registration inlier RMSE. D01 is one recorded enabled-sharing run, not proof of a general performance improvement over disabled sharing.

| Cross-source clearing (R01) | Global costmap update (C01) |
| --- | --- |
| ![R01 recorded clearing](assets/cross-source-clearing.png) | ![C01 recorded global costmap](assets/costmap-update.png) |

See the [experiment archive](reports/kiem_tra_map_2026-11-30/) and [relation records](reports/map_relations/). CSV/JSON and NPZ inputs are included; raw rosbags and videos are not.

## Repository structure

| Path | Purpose |
| --- | --- |
| `scripts/` | Scan registration, map relations, observation processing, sharing and readiness |
| `launch/` | SLAM, localization and sharing launch entry points |
| `config/` | Map relations, SLAM, AMCL and DDS configuration |
| `maps/` | Robot occupancy-grid images and map metadata |
| `nav2_minimal_ws/src/` | ROS 2 packages and custom C++ shared-obstacle costmap layer |
| `tests/` | Python unit and integration tests |
| `docs/` | Technical explanations and detailed deployment guide |
| `reports/` | Archived evaluation evidence and calibration inputs |
| `assets/` | Selected original RViz screenshots and experimental plots |

## Installation and deployment

The system was developed for Linux with ROS 2 Jazzy, Nav2, TurtleBot 4, Cyclone DDS and Python dependencies from [requirements.txt](requirements.txt). GitHub can be accessed from Windows, but running the system requires a compatible ROS installation and robot interfaces.

Clone the repository to the folder `Do_An`, then build the two Nav2 packages:

```bash
git clone https://github.com/LHieu24/ros2-multi-robot-map-sharing.git Do_An
cd Do_An
source /opt/ros/jazzy/setup.bash
export DO_AN_ROOT="$PWD"
cd nav2_minimal_ws
colcon build --symlink-install
source install/setup.bash
```

Install ROS dependencies declared in the packages' `package.xml` files and the Python requirements in the appropriate ROS-compatible environment before starting the nodes.

The operational sequence is:

1. Start per-robot LiDAR filtering and localization; verify AMCL and TF in RViz.
2. Start the relation registry and initializer, and wait for valid map relations.
3. Start observation pipelines, the sharing bridge and the manager.
4. Start Nav2 for each robot using the same relation configuration and the receiver's shared-obstacle topic.

See the complete [two-robot deployment runbook (Vietnamese)](docs/RUNBOOK_VI.md) and [Nav2 workspace instructions](nav2_minimal_ws/README.md) for exact parameters and commands. Always set `project_root` to the actual clone path when launching Nav2; some original defaults are machine-specific.

Archived relationship matrices are tied to the exact map versions used during calibration. Recalibrate if the maps change. Use the archived maps in `reports/kiem_tra_map_2026-11-30/map_da_kiem_tra/` for evaluating the recorded November session, not interchangeably with current maps.

## Tests

Run tests from the repository root in the ROS environment:

```bash
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR=/tmp/do_an_tests \
  PYTHONPATH="$PWD/scripts${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover -s tests -v
```

For the geometry and tracking tests without ROS:

```bash
PYTHONPATH="$PWD/scripts:$PWD/tests" python3 -m unittest \
  test_map_relations test_shared_map_geometry test_obstacle_tracks -v
```

Tests involving ROS messages, launch, TF and live navigation also require the ROS packages and runtime. The retained analysis scripts that read raw bags require the original recordings.

## Limitations and future work

- Registration depends on shared environmental geometry, localization accuracy and synchronized observations; symmetric scenes can be ambiguous.
- SE(2) assumes rigid planar alignment, not map scale changes or local deformation.
- Clearing requires adequate new FREE observations; unobserved cells may remain.
- The current sharing bridge and manager are centralized. Distributed management and uncertainty-aware graph optimization remain future work.
- More repeated trials and controlled comparisons are needed to quantify navigation improvement and scalability.

## Technical documentation

- [Complete methodology (VI)](docs/PHUONG_PHAP_LUAN_TOAN_BO_DO_AN_CHIA_SE_BAN_DO_DA_ROBOT.md)
- [SE(2) multi-map methodology (VI)](docs/PHUONG_PHAP_LUAN_XAC_LAP_QUAN_HE_DA_MAP_SE2.md)
- [Relations via intermediate robots (VI)](docs/PHUONG_PHAP_LIEN_KET_MAP_QUA_ROBOT_TRUNG_GIAN.md)
- [Archived data notes](reports/README.md)

## Attribution and licensing

This repository documents the author's graduation research. The incorporated Nav2 lifecycle-manager code retains the upstream [license](nav2_minimal_ws/src/multi_robot_nav2_minimal/LICENSE.nav2_lifecycle_manager.txt) and [notice](nav2_minimal_ws/src/multi_robot_nav2_minimal/NOTICE.lifecycle_manager.txt). Existing ROS package license declarations have been preserved. No additional repository-wide license is granted by this packaging; confirm the terms for the remaining code and research data before reuse or redistribution.
