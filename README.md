# Autonomous Lawn Mower Simulation (ROS 2 Jazzy + Gazebo Harmonic)

An end-to-end autonomous lawn mower simulation built from scratch for **Ubuntu 24.04**, **ROS 2 Jazzy Jalisco**, and **Gazebo Harmonic** (`ros_gz_sim` + `ros_gz_bridge`). It features EKF sensor fusion (`robot_localization`), online SLAM (`slam_toolbox`), Nav2 navigation, and a power-saving, obstacle-aware Boustrophedon/Roomba coverage planner with live RViz2 mowing-trail visualization.

![Autonomous Lawn Mower Coverage Result](docs/images/coverage_result.png)

---

## Key Features & Benchmark Results

Verified on the `10m × 10m` fenced backyard world containing a tree trunk, garden shed, and raised flowerbed:

| Metric | Observed Result |
| :--- | :--- |
| **Area Covered** | **96.01%** (`68.07 m²` mowed) |
| **Nav2 Recoveries** | **0** (collision-free) |
| **Cleanup Audit** | **0** missed pockets remaining |
| **Blade Power Saving** | Blade automatically **OFF** during transits & U-turns |

---

## System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(DiffDrive, GPU LiDAR, IMU)"] -->|ros_gz_bridge| SENS["/scan, /odom, /imu"]
    SENS --> EKF["robot_localization\n(ekf_node)"]
    EKF -->|/odometry/filtered + odom->base_footprint| SLAM["slam_toolbox\n(Online Async)"]
    SLAM -->|/map + map->odom| NAV["Nav2 Stack\n(RotationShim + RegulatedPurePursuit)"]
    SLAM -->|/map| COV["coverage_planner_node\n(Perimeter + BCD + Cleanup)"]
    COV -->|/cmd_vel_nav| NAV
    COV -->|/mowing_blade_enable| VIS["mowing_visualizer_node\n(/blade_active + /mowing_trail)"]
    NAV -->|/cmd_vel| GZ
```

### Coverage Algorithm
1. **Stage 1 — Perimeter Edge Pass (`WALL_FOLLOW`):** Hugs the outer fences using live `/scan` sectors to trim edges and map all obstacles completely.
2. **Stage 2 — Side-to-Side BCD Sweeps (`SWEEP_STRIPE` + `U_TURN`):** Decomposes interior free space into non-overlapping monotone cells ordered South → North with minimal overlap (`0.36m` lane step for a `0.40m` blade) and smooth moving semicircle U-turns.
3. **Stage 3 — Recorded Coverage Audit & Cleanup:** Tracks every `0.10m` cell in a live coverage grid, automatically mows any missed pockets, publishes `/coverage_status`, and exports a mission log to `~/mower_ws/mowing_logs/coverage_record.json`.

---

## Robot Specifications (`mower_description`)

| Parameter | Value |
| :--- | :--- |
| **Chassis Dimensions** | `0.60m (L) × 0.45m (W) × 0.25m (H)` |
| **Drive Train** | Differential drive (`0.52m` wheel separation, `0.10m` wheel radius) + front caster |
| **Blade Deck** | `0.40m` cutting width |
| **2D GPU LiDAR** | 360° FOV, `0.15m–10.0m` range @ `10 Hz` (`/scan`) |
| **IMU** | 6-axis IMU @ `50 Hz` (`/imu`) |

---

## Workspace Structure

```text
mower_ws/
├── docs/images/coverage_result.png
└── src/
    ├── mower_description/   # URDF/Xacro model, inertia macros, Gazebo plugins, RViz2 config
    ├── mower_sim/           # backyard.sdf world, ros_gz_bridge config, sim.launch.py
    └── mower_nav/           # EKF, SLAM, Nav2 params, coverage planner, trail visualizer, full_sim.launch.py
```

---

## Installation & Quick Start

### 1. Install Dependencies (Ubuntu 24.04 + ROS 2 Jazzy)
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-interfaces \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
  ros-jazzy-rviz2 ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions
```

### 2. Build & Launch Full Autonomous Simulation
```bash
cd ~/mower_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch mower_nav full_sim.launch.py
```

---

## Key ROS 2 Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | 2D GPU LiDAR scan |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF-fused wheel odom + IMU |
| `/map` | `nav_msgs/OccupancyGrid` | Live SLAM map |
| `/coverage_plan` | `nav_msgs/Path` | Planned BCD coverage path |
| `/blade_active` | `std_msgs/Bool` | Active cutting state |
| `/mowing_trail` | `visualization_msgs/Marker` | Painted mowed grass trail in RViz2 |
| `/coverage_status` | `std_msgs/String` | Live JSON coverage percentage & distance |
