# Autonomous Lawn Mower (ROS 2 Jazzy: Simulation + Physical Indoor Bot)

An end-to-end autonomous lawn mower built for **Ubuntu 24.04**, **ROS 2 Jazzy Jalisco**, and **Gazebo Harmonic** (`ros_gz_sim` + `ros_gz_bridge`), plus full **physical indoor robot** integration via [`autonav-physicalbot`](https://github.com/akhiljithvg/autonav-physicalbot.git) (`diff_drive_robot`).

It supports **three complete operating modes**:
1. **Fenced Backyard Mode (`full_sim.launch.py`):** EKF sensor fusion (`robot_localization`), online SLAM (`slam_toolbox`), Nav2, and power-saving BCD/Roomba coverage.
2. **Open-Yard Google Maps Mode (`open_yard_sim.launch.py`):** Wall-less outdoor grass field using **Dual-EKF + RTK-GPS (`navsat_transform_node`)** and an interactive **Google Maps Web UI** (`http://localhost:8085`) where you can search any location, zoom in, draw your lawn boundary and keep-out zones, and launch the mower live.
3. **Indoor Physical Robot Mode (`indoor_physical_mower.launch.py`, No GPS):** Integrates `diff_drive_robot` (Raspberry Pi 4B + RPLidar A1 + Arduino `ros_arduino_bridge` + HiWonder 10-axis IMU) with PD wall-aligned perimeter following, dynamic SLAM `/map` bounds, 5-round cleanup audits, RViz2 coverage visualization, and an offline **Indoor Coverage Web UI** (`http://localhost:8086`).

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
    UI["Google Maps Web UI\n(http://localhost:8085)"] -->|/start_geojson_mission| COV["coverage_planner_node\n(Perimeter + BCD + Cleanup)"]
    GZ["Gazebo Harmonic\n(DiffDrive, LiDAR, IMU, NavSat)"] -->|ros_gz_bridge| SENS["/scan, /odom, /imu, /gps/fix"]
    SENS --> EKF["robot_localization\n(EKF / Dual-EKF + navsat_transform)"]
    EKF -->|/odometry/filtered + TF| SLAM["slam_toolbox / Global Costmap"]
    SLAM -->|/map| NAV["Nav2 Stack\n(RotationShim + RegulatedPurePursuit)"]
    SLAM -->|/map| COV
    COV -->|/cmd_vel_nav| NAV
    COV -->|/mowing_blade_enable| VIS["mowing_visualizer_node\n(/blade_active + /mowing_trail)"]
    VIS -->|/mowing_trail| UI
    NAV -->|/cmd_vel| GZ
```

### Coverage Algorithm
1. **Stage 1 — Perimeter Edge Pass:** Hugs outer fences (`WALL_FOLLOW` in fenced mode) or traces the inset Google Maps GeoJSON polygon (`POLYGON_PERIMETER` in open-yard mode).
2. **Stage 2 — Side-to-Side BCD Sweeps:** Decomposes interior free space into non-overlapping monotone cells ordered South → North with minimal overlap (`0.36m` lane step for a `0.40m` blade) and smooth moving semicircle U-turns.
3. **Stage 3 — Recorded Coverage Audit & Cleanup:** Tracks every `0.10m` cell in a live coverage grid, automatically mows any missed pockets, publishes `/coverage_status`, and exports `~/mower_ws/mowing_logs/coverage_record.json`.

---

## Robot Specifications (`mower_description`)

| Parameter | Value |
| :--- | :--- |
| **Chassis Dimensions** | `0.60m (L) × 0.45m (W) × 0.25m (H)` |
| **Drive Train** | Differential drive (`0.52m` wheel separation, `0.10m` wheel radius) + front caster |
| **Blade Deck** | `0.40m` cutting width |
| **2D GPU LiDAR** | 360° FOV, `0.15m–10.0m` range @ `10 Hz` (`/scan`) |
| **IMU & GPS** | 6-axis IMU @ `50 Hz` (`/imu`) + NavSat GNSS @ `10 Hz` (`/gps/fix`) |

---

## Workspace Structure

```text
mower_ws/
├── docs/images/
│   ├── coverage_result.png
│   ├── indoor_rviz_coverage.jpg
│   └── indoor_webui_coverage.png
└── src/
    ├── diff_drive_robot/    # Physical bot bringup (RPLidar, Arduino bridge, IMU, EKF, Nav2)
    ├── mower_description/   # URDF/Xacro model, inertia macros, Gazebo plugins, RViz2 config
    ├── mower_sim/           # backyard.sdf, open_yard.sdf, ros_gz_bridge config, sim.launch.py
    └── mower_nav/           # EKF, GPS Dual-EKF, SLAM, Nav2, coverage planner, Web UIs (GPS & Indoor)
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

### 2. Build Workspace
```bash
cd ~/mower_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### 3. Launch Option A — Fenced Backyard (SLAM + Auto-Start)
```bash
ros2 launch mower_nav full_sim.launch.py
```

### 4. Launch Option B — Open-Yard Google Maps Web UI (GPS + GeoJSON)
```bash
ros2 launch mower_nav open_yard_sim.launch.py
```
Then open **`http://localhost:8085`** in your browser:
1. **Find Location:** Search any city, park, or address and zoom in on **Google Hybrid Satellite** view.
2. **Mark Area:** Click **+ Lawn Area** (or **Sample Yard**) to draw your mowing boundary, and optionally **+ Keep-Out** for trees/flowerbeds.
3. **Start Mowing:** Click **Start Autonomous Mowing** and watch the mower cut the marked area live in both Google Maps and RViz2/Gazebo.

### 5. Launch Option C — Indoor Physical Mower (`autonav-physicalbot`, No GPS)
Uses `diff_drive_robot` (RPLidar A1 + Arduino `ros_arduino_bridge` + HiWonder IMU + EKF + `slam_toolbox` + Nav2) with indoor coverage planning (`indoor_mower_params.yaml`), PD wall-aligned perimeter following, dynamic SLAM `/map` bounds, and live coverage tracking:

1. **On the Raspberry Pi (hardware drivers):**
   ```bash
   ros2 launch diff_drive_robot real_robot.launch.py
   ```
2. **On the PC (EKF + SLAM + Nav2 + Indoor Coverage Mower + RViz2 + Web UI):**
   ```bash
   cd ~/mower_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
   ros2 launch mower_nav indoor_physical_mower.launch.py
   ```
   *(To run on a pre-saved static indoor map instead of live SLAM, pass `slam:=False map:=/path/to/map.yaml` and set **2D Pose Estimate** in RViz2. To test in simulation with the `diff_drive_robot` Gazebo world, pass `use_sim_time:=true`.)*

3. **Monitor Coverage Live:**
   - **RViz2 (`indoor_mower.rviz`):** Shows `/map`, `/scan`, `/coverage_plan`, and green `/mowing_trail`.
   - **Offline Indoor Web UI (`http://localhost:8086`):** Shows live coverage %, mowed area (`m²`), covered/uncovered cells (`/coverage_grid`), robot pose, and **Cover Unmowed Areas** (`/re_cover_unmowed`) / **Stop Mower** (`/stop_mowing`) buttons.

![Indoor Mower Offline Web UI — 100% Coverage](docs/images/indoor_webui_coverage.png)
![Indoor Mower RViz2 Coverage Trail](docs/images/indoor_rviz_coverage.jpg)

---

## Key ROS 2 Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | 2D GPU LiDAR scan |
| `/gps/fix` | `sensor_msgs/NavSatFix` | Simulated GNSS fix for open-yard mode |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF-fused wheel odom + IMU |
| `/map` | `nav_msgs/OccupancyGrid` | Live SLAM map (fenced mode) |
| `/yard_boundary` | `nav_msgs/Path` | Marked Google Maps boundary in RViz2 |
| `/coverage_plan` | `nav_msgs/Path` | Planned BCD coverage path |
| `/blade_active` | `std_msgs/Bool` | Active cutting state |
| `/mowing_trail` | `visualization_msgs/Marker` | Painted mowed grass trail in RViz2 |
| `/coverage_grid` | `nav_msgs/OccupancyGrid` | Live covered (`50`), uncovered (`0`), and obstacle (`100`) cells |
| `/coverage_status` | `std_msgs/String` | Live JSON coverage percentage, area, & distance |
| `/re_cover_unmowed` | `std_msgs/Empty` | Re-audit and cover any remaining uncovered areas |
