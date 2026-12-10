# Autonomous Lawn Mower Simulation (ROS 2 Jazzy + Gazebo Harmonic)

End-to-end autonomous lawn mower simulation workspace for **Ubuntu 24.04**, **ROS 2 Jazzy Jalisco**, and **Gazebo Harmonic** (`ros_gz_sim` + `ros_gz_bridge`).

## Packages
- **`mower_description`** — Differential-drive mower URDF/Xacro, inertia macros, Gazebo Harmonic plugins (DiffDrive, JointStatePublisher, 2D GPU LiDAR, IMU), and RViz2 config.
- **`mower_sim`** — Backyard SDF world (`10m × 10m` fenced yard with tree trunk, garden shed, and flowerbed), `ros_gz_bridge` config, and simulation launch file.
- **`mower_nav`** — `robot_localization` EKF sensor fusion (`/odom` + `/imu`), `slam_toolbox`, Nav2 (`RotationShimController` + `RegulatedPurePursuitController`), power-saving area-by-area BCD/Roomba coverage planner, and RViz mowing trail visualizer.

## Quick Start

```bash
cd ~/mower_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch mower_nav full_sim.launch.py
```
