# Comprehensive Setup Guide: ROS 2 + Google Cartographer + Webots LiDAR & IMU Integration

This guide provides the complete, end-to-end setup instructions to install ROS 2 and Google Cartographer in WSL2 (Ubuntu 22.04 LTS / Jammy or Ubuntu 24.04 LTS / Noble), build the ROS 2 Cartographer integration packages, and bridge Webots LiDAR and IMU telemetry to Cartographer for SLAM mapping and localization.

---

## 1. WSL 2 Ubuntu Installation & Initialization

From your Windows PowerShell terminal:

```powershell
# Install Ubuntu 22.04 LTS (Recommended for ROS 2 Humble) or Ubuntu 24.04 LTS (ROS 2 Jazzy)
wsl --install -d Ubuntu-22.04

# Launch Ubuntu in WSL2
wsl -d Ubuntu-22.04
```

---

## 2. ROS 2 Installation (Inside WSL2 Ubuntu)

Run the following commands inside your WSL2 terminal:

```bash
# Update package index and set locale
sudo apt update && sudo apt install -y locales curl gnupg lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 GPG key and official repository
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Update and install ROS 2 Desktop and dev tools
sudo apt update
# For Ubuntu 22.04: ROS 2 Humble | For Ubuntu 24.04: ROS 2 Jazzy
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep python3-vcstool

# Initialize rosdep
sudo rosdep init
rosdep update

# Add ROS environment setup to bashrc
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source /opt/ros/humble/setup.bash
```

---

## 3. Google Cartographer Installation

Install Google Cartographer and the ROS 2 Cartographer packages directly via apt:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-cartographer \
  ros-humble-cartographer-ros \
  ros-humble-nav2-map-server \
  ros-humble-tf2-tools \
  ros-humble-robot-state-publisher
```

---

## 4. Webots to ROS 2 Cartographer Architecture

The Webots robot has:
- **LiDAR**: `ms200k_lidar`
- **IMU**: `bno08x_imu` (Orientation/Quaternion) + `accelerometer` + `gyro`
- **Frame Tree**: `map` -> `odom` -> `base_link` -> `laser` & `imu_link`

### Communication Pipeline:
1. **Webots Python Controller Bridge**: Connects to Webots controller API, reads `ms200k_lidar`, `gyro`, `accelerometer`, and `bno08x_imu`, and publishes ROS 2 standard topics:
   - `/scan` (`sensor_msgs/msg/LaserScan`)
   - `/imu` (`sensor_msgs/msg/Imu`)
   - `/odom` (`nav_msgs/msg/Odometry` or via TF odometry)
   - `/tf` (`tf2_msgs/msg/TFMessage`) for `base_link` -> `laser` & `imu_link`
2. **Google Cartographer Node**: Subscribes to `/scan` and `/imu`, performs 2D submap scan matching and loop closure, and outputs `/map` and optimized poses.

---

## 5. Cartographer Configuration (`folkrace_2d.lua`)

Use [`config/folkrace_2d.lua`](../config/folkrace_2d.lua). Copy it to the config folder of your ROS 2 workspace and tune it there, not in this guide.

---

## 6. Webots ROS 2 Publisher Node

The bridge is [`scripts/webots_cartographer_bridge.py`](../scripts/webots_cartographer_bridge.py) (`WebotsCartographerBridgeNode`). It publishes `/scan`, `/imu` and the static transforms from `base_link` to the sensors, including the sensor mounting offsets.

---

## 7. Running SLAM with Cartographer

1. **Launch Cartographer Node**:
   ```bash
   ros2 launch cartographer_ros cartographer.launch.py \
     cartographer_config_dir:=/path/to/config \
     configuration_basename:=folkrace_2d.lua
   ```

2. **Launch Occupancy Grid Node (for standard `/map` visualization in RViz2)**:
   ```bash
   ros2 launch cartographer_ros occupancy_grid.launch.py \
     resolution:=0.05 \
     publish_period_sec:=1.0
   ```

3. **Launch RViz2**:
   ```bash
   rviz2
   ```
   - Set Fixed Frame to `map`.
   - Add **Map** display (`/map`).
   - Add **LaserScan** display (`/scan`).
   - Add **TF** display.
