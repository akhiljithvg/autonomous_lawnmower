# 🤖 Autonomous Mobile Robot (ROS 2 Jazzy)

A complete autonomous differential-drive robot built with **ROS 2 Jazzy Jalisco** on **Ubuntu 24.04**. Supports both a **physical robot** (Raspberry Pi 4B + Slamtec RPLidar A1 + Arduino `ros_arduino_bridge` + MDD10A + wheel encoders) and **Gazebo Harmony simulation**, with full **SLAM (`slam_toolbox`)** and **Autonomous Navigation (`Nav2`)**.

---

## 📸 Screenshots
![Gazebo](./images/gazebo.png)
![Navigation](./images/simulation_screenshot.png)

---

## ✨ Features

* **🤖 Physical Robot Bringup:** Distributed ROS 2 architecture (hardware drivers + EKF on Raspberry Pi 4B; SLAM, Nav2, and RViz2 on remote PC).
* **🕹️ Teleoperation:** Manual control using `teleop_twist_keyboard`.
* **🗺️ SLAM (Simultaneous Localization & Mapping):** 2D occupancy grid mapping using `slam_toolbox`.
* **🧠 Autonomous Navigation:** Full **Nav2** stack (AMCL localization, Navfn global planner, DWB local controller, velocity smoother, collision monitor).
* **🧪 Simulation Support:** Gazebo Harmony world, URDF/Xacro model, and `ros_gz_bridge`.

---

## 🔌 Physical Hardware Setup

### Bill of Materials
| Component | Model / Spec | Connection |
| :--- | :--- | :--- |
| **Onboard Computer** | Raspberry Pi 4B (Ubuntu 24.04, ROS 2 Jazzy) | Wi-Fi / LAN (same network & `ROS_DOMAIN_ID` as PC) |
| **2D LiDAR** | Slamtec RPLidar A1 | CP2102 USB-UART (`/dev/ttyUSB0`, `115200` baud) |
| **Motor Controller MCU** | Arduino (running `ros_arduino_bridge`) | FT232R USB-UART (`/dev/ttyUSB1`, `57600` baud) |
| **10-Axis IMU** | HiWonder / WitMotion 10-Axis IMU | CH340 USB-UART (`/dev/ttyUSB2`, `9600` baud `0x55` protocol) |
| **Motor Driver** | Cytron MDD10A (`MDD10A_MOTOR_DRIVER`) | Wired to Arduino digital/PWM pins |
| **Drive Motors** | 2x DC Geared Motors with Quadrature Encoders | Wired to MDD10A & Arduino interrupt/PCINT pins |

### Arduino Wiring (`ros_arduino_bridge`)

#### Motor Driver (`MDD10A_MOTOR_DRIVER`)
| Motor | Signal | Arduino Pin |
| :--- | :--- | :--- |
| **Left Motor (M1)** | `M1_PWM` | Pin `10` (PWM) |
| **Left Motor (M1)** | `M1_DIR` | Pin `6` |
| **Right Motor (M2)** | `M2_PWM` | Pin `9` (PWM) |
| **Right Motor (M2)** | `M2_DIR` | Pin `5` |

#### Wheel Encoders (`ARDUINO_ENC_COUNTER`)
| Encoder | Channel | Arduino Pin | Port |
| :--- | :--- | :--- | :--- |
| **Left Encoder** | `LEFT_ENC_PIN_A` | Pin `2` | `PD2` |
| **Left Encoder** | `LEFT_ENC_PIN_B` | Pin `3` | `PD3` |
| **Right Encoder** | `RIGHT_ENC_PIN_A` | Pin `A4` | `PC4` |
| **Right Encoder** | `RIGHT_ENC_PIN_B` | Pin `A5` | `PC5` |

> **Note:** `launch/real_robot.launch.py` binds all 3 USB devices (RPLidar A1, Arduino, HiWonder IMU) via persistent `/dev/serial/by-id/...` paths, while `robot_state_publisher` and `ekf_filter_node` run on the PC for low-latency TF and EKF fusion (`odom0` + `imu0` `vyaw`).

---

## 🛠️ Software Setup

### 1. Raspberry Pi 4B Setup (Robot)

1. **Install ROS 2 Jazzy dependencies & build tools:**
   ```bash
   sudo apt update && sudo apt install -y \
     build-essential python3-serial \
     ros-jazzy-rplidar-ros \
     ros-jazzy-robot-localization \
     ros-jazzy-robot-state-publisher \
     ros-jazzy-joint-state-publisher \
     ros-jazzy-xacro
   ```
2. **Ensure serial port permissions (`dialout` group):**
   ```bash
   sudo usermod -aG dialout $USER
   # Log out and back in if you were just added to dialout
   ```
3. **Clone and build the workspace:**
   ```bash
   mkdir -p ~/ak_ws/src
   cd ~/ak_ws/src
   git clone https://github.com/akhiljithvg/autonav-physicalbot.git
   cd ~/ak_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --packages-select diff_drive_robot
   source install/setup.bash
   ```

### 2. Remote PC Setup (SLAM, Nav2, RViz2)

1. **Install ROS 2 Jazzy navigation & simulation packages:**
   ```bash
   sudo apt update && sudo apt install -y \
     ros-jazzy-navigation2 \
     ros-jazzy-nav2-bringup \
     ros-jazzy-slam-toolbox \
     ros-jazzy-robot-localization \
     ros-jazzy-teleop-twist-keyboard \
     ros-jazzy-ros-gz
   ```
2. **Clone and build the workspace:**
   ```bash
   mkdir -p ~/ak_ws/src
   cd ~/ak_ws/src
   git clone https://github.com/akhiljithvg/autonav-physicalbot.git
   cd ~/ak_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --packages-select diff_drive_robot
   source install/setup.bash
   ```
3. **Network & Clock Sync:**
   * Ensure both the Pi and PC are on the same network and use the same `ROS_DOMAIN_ID` (default `0`).
   * Keep the Pi and PC clocks synchronized (e.g., via NTP/`chrony`) to prevent TF extrapolation or `Message Filter dropping message` warnings.

---

## 🚗 Physical Robot Usage Guide

### Step 1: Start Robot Hardware (on Raspberry Pi)
```bash
ssh pi@<PI_IP_ADDRESS>
cd ~/ak_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch diff_drive_robot real_robot.launch.py
```
This launches on the Pi:
* `rplidar_composition` (CP2102 `/dev/serial/by-id/...`, `115200` baud, `Sensitivity` scan mode, `frame_id: laser_frame`, `respawn=True`)
* `serial_motor_bridge.py` (FT232R `/dev/serial/by-id/...`, `57600` baud `ros_arduino_bridge` protocol: `m <l> <r>\r`, `e\r`, `r\r`; calibrated `wheel_separation: 0.18` m, `wheel_radius: 0.0335` m, `ticks_per_rev: 1577.0`)
* `hiwonder_imu_node.py` (CH340 `/dev/serial/by-id/...`, `9600` baud `0x55` protocol, `25 Hz` `/imu` in `imu_link`)

(`robot_state_publisher` and `ekf_filter_node` run automatically on the PC when `use_sim_time:=false`.)

Optional launch arguments for `real_robot.launch.py`:
```bash
ros2 launch diff_drive_robot real_robot.launch.py \
  lidar_port:=/dev/ttyUSB0 lidar_baudrate:=115200 \
  motor_port:=/dev/ttyUSB1 motor_baudrate:=57600
```

---

### Step 2: Map the Environment (SLAM on PC)
Keep `real_robot.launch.py` running on the Pi.

1. **Terminal 1 — Start `slam_toolbox` + RViz2:**
   ```bash
   source ~/ak_ws/install/setup.bash
   ros2 launch diff_drive_robot mapping.launch.py use_sim_time:=false
   ```
2. **Terminal 2 — Drive the robot manually to scan the room:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
3. **Terminal 3 — Save the map when finished:**
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/ak_ws/src/Autonomous-Navigation-Robot/maps/office_map
   ```
   This saves `office_map.pgm` and `office_map.yaml`.
4. Press `Ctrl+C` in Terminal 1 (`mapping.launch.py`) and Terminal 2 (`teleop_twist_keyboard`).

---

### Step 3: Autonomous Navigation (Nav2 + Live SLAM on PC)
Keep `real_robot.launch.py` running on the Pi. By default, `navigation.launch.py` runs `slam:=True` (`slam_toolbox` + Nav2) so the map updates continuously while navigating:

```bash
source ~/ak_ws/install/setup.bash
ros2 launch diff_drive_robot navigation.launch.py use_sim_time:=false
```

In **RViz2**, click **Nav2 Goal** and drag on your target destination to start autonomous navigation.

*(If you want to navigate on a frozen static map with AMCL instead, pass `slam:=False map:=$HOME/ak_ws/src/Autonomous-Navigation-Robot/maps/office_map.yaml` and set **2D Pose Estimate** first.)*

---

## 🔧 Tuning & Troubleshooting

* **Robot dimensions / encoder calibration:** Adjust `wheel_separation`, `wheel_radius`, `ticks_per_rev`, and `pid_rate` in `scripts/serial_motor_bridge.py` to match your physical chassis and encoders.
* **USB ports swapped:** Check `udevadm info -q property -n /dev/ttyUSB0 | grep ID_MODEL` (CP2102 is RPLidar; FT232R is Arduino) and pass `lidar_port:=... motor_port:=...` if needed.
* **TF / `Message Filter dropping message`:** Caused by clock skew between the Pi and PC, or `/odom` not publishing. Sync system clocks on both machines.
* **Nav2 Jazzy compatibility:** `config/nav2_params.yaml` is configured for ROS 2 Jazzy (`nav2_amcl::DifferentialMotionModel`, `collision_monitor` 2D polygon string format, default Jazzy `bt_navigator` plugins, and `bond_timeout: 0.0`).

---

## 🧪 Simulation Mode (Gazebo Harmony)

1. **Launch Simulation:**
   ```bash
   export GZ_SIM_RESOURCE_PATH=~/ak_ws/src/autonav-physicalbot/assets/gazebo_models:$GZ_SIM_RESOURCE_PATH
   source ~/ak_ws/install/setup.bash
   ros2 launch diff_drive_robot robot.launch.py use_sim_time:=true
   ```
2. **Mapping (Simulation):**
   ```bash
   ros2 launch diff_drive_robot mapping.launch.py use_sim_time:=true
   ```
3. **Navigation (Simulation):**
   ```bash
   ros2 launch diff_drive_robot navigation.launch.py use_sim_time:=true map:=$HOME/ak_ws/src/autonav-physicalbot/maps/gazebo_map.yaml
   ```

---

## 📂 Project Structure

```bash
diff_drive_robot/
├── config/             # EKF, Nav2, SLAM Toolbox, BNO055, and GZ bridge configs
├── launch/             # real_robot.launch.py, mapping.launch.py, navigation.launch.py, robot.launch.py, rsp.launch.py
├── maps/               # Saved maps (.yaml and .pgm/.png)
├── rviz/               # RViz2 configurations (mapping.rviz, nav2.rviz, bot.rviz)
├── scripts/            # serial_motor_bridge.py (ros_arduino_bridge ROS 2 node)
├── urdf/               # Robot description (robot.urdf, robot.gazebo, inertial_macros.xacro)
├── worlds/             # Gazebo world files
├── CMakeLists.txt
└── package.xml
```

---

## 👨‍💻 Author

**Akhiljith Gigi**
* GitHub: [@akhiljithvg](https://github.com/akhiljithvg)
