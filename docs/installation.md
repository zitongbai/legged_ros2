# Installation Guide for Legged ROS2

This document provides step-by-step instructions to install and set up the Legged ROS2 package for controlling, simulating, and deploying legged robots.

[TOC]


## Local Run

### Environment

- Ubuntu 22.04 LTS
- ROS 2 Humble

### Prerequisites

Before installing Legged ROS2, make sure the following prerequisites are ready:

1. **ROS 2 Humble**: Follow the official ROS 2 installation guide for Humble [here](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
2. **ROS 2 Control**: Install ROS 2 Control packages:
   ```bash
   sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers
   ```
3. **Unitree ROS 2**: Download and build Unitree ROS 2 by following the instructions in the [Unitree ROS 2 repository](https://github.com/unitreerobotics/unitree_ros2).
   - Remember to modify `setup.sh` (for real robot) or `setup_local.sh` (for simulation) for your setup, including ROS distribution, path to `unitree_ros2/cyclonedds_ws/install/setup.bash`, and network configuration.
   - Many operations later will require sourcing either `setup.sh` or `setup_local.sh` in `unitree_ros2`.

### Installation

1. **Clone the repository**:
   ```bash
   cd ~/legged_ws/src
   git clone https://github.com/zitongbai/legged_ros2.git
   ```
2. **Install ONNX Runtime** using the host architecture. See [local dependencies](../third_party/README.md) for the offline option and pinned vendor sources.
   ```bash
   cd ~/legged_ws/src/legged_ros2
   scripts/setup/onnxruntime.sh
   scripts/setup/mujoco4.sh
   scripts/setup/mujoco_models.py
   ```
   The last two scripts prepare [MuJoCo 4 simulation](mujoco4.md). For hardware-only builds, skip both and append `--cmake-args -DBUILD_MUJOCO_SIM=OFF` to the build command.

   If your Unitree workspace does not provide `unitree_api`, `unitree_go` and `unitree_hg`, run `scripts/setup/unitree_msgs.sh` from the repository root to build the pinned message packages. The installed lidar service tool uses `unitree_api`.

3. **Install dependencies** with `rosdep`:
   ```bash
   cd ~/legged_ws
   rosdep install --from-paths src --ignore-src -r -y
   ```
4. **Build the workspace** with `colcon`:
   ```bash
   source path/to/your/unitree_ros2/setup.sh  # or setup_local.sh for simulation
   colcon build --symlink-install
   ```

After installation, continue with the [Usage Guide](usage.md).
