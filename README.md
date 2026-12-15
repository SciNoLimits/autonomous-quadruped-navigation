# Autonomous Quadruped Navigation

ROS 2 packages and Gazebo Harmonic worlds for simulating and navigating the **Unitree Go2** quadruped. The stack combines CHAMP locomotion, Gazebo sensor simulation, 2D and 3D mapping, Nav2 path planning, frontier exploration, and RTAB-Map localization.

**Environment:** ROS 2 Jazzy · Gazebo Harmonic · Ubuntu 24.04

---

## Overview

The repository provides two complementary navigation stacks:

- **slam_toolbox + Nav2:** build a 2D map while exploring or navigate against a newly built map.
- **RTAB-Map + Nav2:** perform graph SLAM or load a saved RTAB-Map database for localization and inspection navigation.

The simulated Go2 mirrors the real-robot ROS topic contract, allowing the navigation and perception nodes to remain largely simulator-independent.

```text
Gazebo Harmonic
      |
      +-- Go2 model and joint controllers
      +-- L1 3D LiDAR
      +-- RGB and depth camera
      +-- IMU
      |
      v
ros_gz_bridge
      |
      v
CHAMP locomotion + robot localization
      |
      +-- /odom and TF
      +-- /scan and filtered PointCloud2
      |
      +--> slam_toolbox or RTAB-Map --> /map + map->odom
      |
      +--> Nav2 --> local/global costmaps + NavigateToPose
      |
      v
    /cmd_vel
      |
      v
CHAMP gait controller --> Gazebo joint effort controllers
```

---

## Features

- Gazebo Harmonic simulation of Unitree Go2
- CHAMP gait generation and quadruped joint control
- `gz_ros2_control` effort controllers
- Realistic staggered bringup for simulation, controllers, and locomotion
- L1 LiDAR point-cloud to 2D scan conversion
- LiDAR self-filtering to remove the robot body
- CHAMP/IMU/Gazebo odometry and EKF-based state estimation
- SLAM with `slam_toolbox`
- Graph SLAM and localization with RTAB-Map
- Nav2 controller, planner, smoother, behavior, and BT navigator
- Frontier-based autonomous exploration
- Optional velocity arbitration and collision monitoring
- RViz2 configurations for exploration and inspection
- Static and dynamic Gazebo worlds

---

## Repository Packages

| Package | Purpose |
| --- | --- |
| `champ` | CHAMP kinematics, gait, odometry, and body-controller headers |
| `champ_base` | CHAMP ROS 2 controller and state-estimation nodes |
| `champ_bringup` | CHAMP bringup launch files and hardware bridges |
| `champ_description` | Generic CHAMP robot descriptions |
| `champ_msgs` | CHAMP-specific ROS 2 messages |
| `go2_description` | Go2 URDF/Xacro model, LiDAR, camera, sensors, meshes, and Gazebo plugins |
| `go2_config` | Robot joints, links, gait, EKF, maps, and launch configuration |
| `go2_bringup` | Main Gazebo, SLAM, RTAB-Map, Nav2, exploration, and RViz launch files |
| `go2_exploration` | Frontier explorer and Go2 LiDAR self-filter |
| `go2_perception` | Python LiDAR point-cloud-to-LaserScan processor |
| `go2_worlds` | Gazebo model and warehouse world resources |

---

## Repository Layout

```text
.
├── champ/
├── champ_base/
├── champ_bringup/
├── champ_description/
├── champ_msgs/
├── go2_bringup/
│   ├── config/
│   ├── launch/
│   └── rviz/
├── go2_config/
│   ├── config/
│   ├── launch/
│   ├── maps/
│   └── worlds/
├── go2_description/
│   ├── launch/
│   ├── meshes/
│   ├── urdf/
│   └── xacro/
├── go2_exploration/
├── go2_perception/
└── go2_worlds/
    ├── models/
    └── worlds/
```

---

## Prerequisites

Required:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- `colcon`
- `rosdep`
- Xacro
- CHAMP and navigation dependencies

On a clean Jazzy desktop system, install the repository dependencies with:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-rtabmap-slam \
  ros-jazzy-rtabmap-util \
  ros-jazzy-octomap-server \
  ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-robot-localization \
  ros-jazzy-twist-mux \
  python3-colcon-common-extensions \
  python3-rosdep \
  xacro
```

The exact set of available Debian package names can vary by ROS repository configuration. Use `rosdep` as the source of truth after cloning:

```bash
sudo rosdep init
rosdep update
```

---

## Build

This repository can be built directly as a colcon workspace because all ROS packages are top-level directories.

```bash
cd autonomous-quadruped-navigation

rosdep install --from-paths . --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
```

For a persistent shell setup:

```bash
echo "source ~/autonomous-quadruped-navigation/install/setup.bash" >> ~/.bashrc
```

Each new terminal should source the workspace before running any launch or ROS command.

---

## Quick Start

### 1. Run the Go2 simulation and CHAMP gait controller

```bash
source install/setup.bash

ros2 launch go2_bringup go2_champ.launch.py
```

Run headless:

```bash
ros2 launch go2_bringup go2_champ.launch.py headless:=true
```

Spawn in another world or position:

```bash
ros2 launch go2_bringup go2_champ.launch.py \
  world:=warehouse.sdf \
  spawn_x:=0.0 \
  spawn_y:=0.0 \
  spawn_yaw:=0.0
```

Available top-level arguments:

| Argument | Default | Description |
| --- | --- | --- |
| `headless` | `false` | Hide the Gazebo window |
| `world` | `warehouse.sdf` | Gazebo world filename |
| `champ` | `true` | Enable the CHAMP gait controller |
| `spawn_x` | `0.0` | Initial X position |
| `spawn_y` | `0.0` | Initial Y position |
| `spawn_yaw` | `0.0` | Initial yaw in radians |

### 2. Send a walking command

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

Stop the robot:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

---

## Mapping and Exploration

### SLAM with slam_toolbox

Start Gazebo, LiDAR conversion, and 2D SLAM:

```bash
ros2 launch go2_bringup slam.launch.py
```

Headless mode:

```bash
ros2 launch go2_bringup slam.launch.py headless:=true
```

Run SLAM only when Gazebo is already launched:

```bash
ros2 launch go2_bringup slam.launch.py with_sim:=false
```

Save the generated map:

```bash
mkdir -p ~/go2_maps
ros2 run nav2_map_server map_saver_cli \
  -f ~/go2_maps/warehouse \
  --ros-args -p use_sim_time:=true
```

This creates `warehouse.yaml` and `warehouse.pgm`.

### Autonomous frontier exploration

Launch the simulation, SLAM, Nav2, and frontier explorer together:

```bash
ros2 launch go2_bringup explore.launch.py
```

Headless:

```bash
ros2 launch go2_bringup explore.launch.py headless:=true
```

`frontier_explorer` subscribes to `/map`, finds free cells adjacent to unknown cells, prioritizes useful and reachable frontiers, and sends Nav2 `NavigateToPose` goals. RViz can show discovered frontiers on `/explore/frontiers`.

---

## Nav2

Start Nav2 without an external simulation:

```bash
ros2 launch go2_bringup nav2.launch.py
```

The default configuration uses the params in `go2_bringup/config/nav2_params.yaml` and starts:

- `controller_server`
- `smoother_server`
- `planner_server`
- `behavior_server`
- `bt_navigator`
- navigation lifecycle manager

With no safety chain enabled, the controller publishes directly to `/cmd_vel`.

### Optional safety chain

```bash
ros2 launch go2_bringup nav2.launch.py use_safety:=true
```

The optional chain is:

```text
Nav2 -> /cmd_vel_nav
     -> twist_mux -> /cmd_vel_mux
     -> velocity_smoother -> /cmd_vel_smoothed
     -> collision_monitor -> /cmd_vel
```

Velocity sources and priorities:

| Source | Topic | Priority |
| --- | --- | --- |
| Navigation | `/cmd_vel_nav` | 10 |
| Teleoperation | `/cmd_vel_teleop` | 50 |
| Emergency stop | `/cmd_vel_estop` | 100 |

Emergency stop:

```bash
ros2 topic pub -r 10 /cmd_vel_estop geometry_msgs/msg/Twist "{}"
```

Stop publishing to `/cmd_vel_estop` to release the override.

---

## RTAB-Map

### Fresh graph SLAM

```bash
ros2 launch go2_bringup rtabmap_slam.launch.py \
  world:=warehouse.sdf \
  headless:=false
```

### Continue an existing database

```bash
ros2 launch go2_bringup rtabmap_slam.launch.py \
  world:=warehouse.sdf \
  continue_map:=true
```

### Localization against a saved database

```bash
ros2 launch go2_bringup rtabmap_slam.launch.py \
  world:=warehouse.sdf \
  localization:=true
```

RTAB-Map uses filtered 3D LiDAR data and the fused `/odom` topic. It publishes the map-to-odom transform, `/map`, `/rtabmap/cloud_map`, `/rtabmap/mapGraph`, and `/rtabmap/mapData`. The RGB and depth cameras remain available to downstream inspection nodes.

Save RTAB-Map state using the standard RTAB-Map database workflow; the default database location is `~/.ros/rtabmap.db`.

---

## Inspection and Demo Launches

The repository contains inspection-navigation and one-command demo launch files:

```bash
ros2 launch go2_bringup inspection_nav.launch.py
ros2 launch go2_bringup demo.launch.py
```

The inspection stack expects externally provided facility assets and companion packages that are not included in this repository:

- `go2_inspection`
- `go2_inspection_interfaces`
- A facility world and matching saved RTAB-Map database
- Static map YAML and zone YAML files under `~/.go2_maps`

The launch files therefore remain references to a larger inspection deployment; core simulation, 2D SLAM, frontier exploration, and Nav2 bringup are usable directly from this repository.

---

## World and Map Files

Gazebo worlds:

- `go2_worlds/worlds/warehouse.sdf`
- `go2_config/worlds/basic.world`
- `go2_config/worlds/default.world`
- `go2_config/worlds/outdoor.world`
- `go2_config/worlds/playground.world`

Saved map examples:

- `go2_config/maps/map.pgm` / `map.yaml`
- `go2_config/maps/playground.pgm` / `playground.yaml`

---

## ROS Topics

Primary topics:

| Topic | Type | Direction / Purpose |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | CHAMP and Nav2 velocity command |
| `/odom` | `nav_msgs/Odometry` | Fused robot odometry |
| `/odom_gz` | `nav_msgs/Odometry` | Gazebo odometry ground signal |
| `/imu/data` | `sensor_msgs/Imu` | IMU bridge output used by estimation |
| `/utlidar/cloud_deskewed` | `sensor_msgs/PointCloud2` | 3D LiDAR cloud |
| `/utlidar/cloud_filtered` | `sensor_msgs/PointCloud2` | LiDAR cloud with robot-body points removed |
| `/scan` | `sensor_msgs/LaserScan` | Flattened 2D LiDAR scan |
| `/camera/image_raw` | `sensor_msgs/Image` | Front RGB camera |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Registered depth image |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Camera intrinsics |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM or static map |
| `/explore/frontiers` | `visualization_msgs/MarkerArray` | Frontier visualization |

Use `ros2 topic list`, `ros2 topic hz <topic>`, and `rviz2` for runtime verification.

---

## TF Frames

The main transform chain is:

```text
map
└── odom
    └── base_link
        ├── trunk
        ├── utlidar_lidar
        ├── camera_link
        │   └── camera_link_optical
        ├── lf/rf/lh/rh hip, upper-leg, lower-leg, and foot links
        └── imu_link
```

Inspect the live TF tree:

```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

---

## Configuration

Important configuration files:

| File | Purpose |
| --- | --- |
| `go2_config/config/gait/gait.yaml` | CHAMP gait and velocity limits |
| `go2_config/config/joints/joints.yaml` | Joint-name mapping |
| `go2_config/config/links/links.yaml` | Leg-link mapping |
| `go2_bringup/config/ros_gz_bridge_champ.yaml` | Gazebo to ROS topic bridge |
| `go2_bringup/config/pointcloud_to_laserscan.yaml` | LiDAR flattening |
| `go2_bringup/config/slam_toolbox.yaml` | 2D SLAM tuning |
| `go2_bringup/config/nav2_params.yaml` | Nav2 for SLAM-stack operation |
| `go2_bringup/config/nav2_params_rtab.yaml` | Nav2 for RTAB-Map localization |
| `go2_bringup/config/twist_mux.yaml` | Navigation, teleop, and emergency-stop priorities |
| `go2_bringup/rviz/explore.rviz` | Frontier exploration view |
| `go2_bringup/rviz/inspection.rviz` | Inspection navigation view |

Gazebo model discovery is handled in `go2_champ.launch.py` through `GZ_SIM_RESOURCE_PATH` and `GZ_SIM_SYSTEM_PLUGIN_PATH`.

---

## Troubleshooting

### Gazebo cannot find a model

Confirm the world and workspace are sourced, then launch with the repository package installed:

```bash
source install/setup.bash
ros2 pkg prefix go2_worlds
```

The `go2_champ` launch file sets model and plugin resource paths automatically.

### The robot appears limp or collapses

Wait for the staged controller bringup to complete. The Gazebo controller sequence is approximately:

1. Start Gazebo
2. Start robot-state publisher
3. Spawn the model
4. Spawn joint-state controller
5. Spawn effort controller
6. Start CHAMP gait controller

If the CHAMP controller is disabled, joint torques are not actively held.

### Nav2 never becomes active

Check lifecycle states:

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
```

The navigation launch waits for the required nodes and starts them with lifecycle `autostart: true`.

### SLAM receives no scan

Verify that these topics are live:

```bash
ros2 topic hz /utlidar/cloud_filtered
ros2 topic hz /scan
ros2 topic echo /tf --once
```

`slam.launch.py` starts the robot-body self-filter and the point-cloud-to-laser-scan converter. LiDAR and TF must both be publishing for mapping.

### DDS discovery is unreliable

For known-working local simulation setups, the launch documentation may specify:

```bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

Restart the ROS processes after changing DDS transport settings.

---

## Development Status

Implemented in this repository:

- Gazebo Harmonic Go2 simulation
- CHAMP locomotion bringup
- LiDAR, IMU, RGB camera, depth camera, and odometry bridges
- EKF-oriented state-estimation configuration
- 2D SLAM with `slam_toolbox`
- Nav2 localization/planning launch support
- Frontier-based autonomous exploration
- RTAB-Map 3D graph-SLAM and localization
- 3D OctoMap visualization
- Optional teleop and emergency-stop velocity chain

Incomplete or external:

- The larger inspection mission packages
- Pre-generated facility worlds and databases
- Some launch files reference assets not tracked in this repository
- Performance and navigation-benchmark results

---

## License

No single root license file is present. Package licensing currently differs:

- `go2_bringup`, `go2_exploration`, and `go2_worlds` declare MIT
- Several Go2 and CHAMP packages declare BSD
- Third-party models and meshes remain subject to their original licenses

Review individual package manifests and model metadata before redistributing this repository or its assets.
